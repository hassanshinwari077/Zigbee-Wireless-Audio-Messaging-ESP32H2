#define IS_COORDINATOR 1
/* Experimental Zigbee live push-to-talk. Network startup adapted from
 * Espressif's CC0 customized_devices examples. ESP-IDF 5.5 / EZB SDK.
 * This is a separate experimental firmware, not the voice-note firmware. */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "alarm_timer.h"
#include "esp_zigbee.h"
#include "ezbee/aps.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#if IS_COORDINATOR
#include "data_producer.h"
#include "data_stream_server.h"
#else
#include "data_consumer.h"
#include "data_stream_client.h"
#endif

#define RATE 8000
#define FRAME_SAMPLES 120             /* 15 ms */
#define ADPCM_BYTES (FRAME_SAMPLES / 2)
#define HEADER_BYTES 9
#define PACKET_BYTES (HEADER_BYTES + ADPCM_BYTES)
#define VOICE_CLUSTER 0xFFC0
#define VOICE_EP 1
#define PTT GPIO_NUM_9
#define PLAY_GAIN 6                   /* saturating gain; reduce if distorted */
#define PREBUFFER 4                   /* 60 ms nominal */
#define RX_QUEUE_LEN 9
#define MAX_IN_FLIGHT 4
#define PEER_NONE 0xFFFF
#define HELLO 1
#define HELLO_REPLY 2
#define VOICE 3
#define MAGIC 0xA7

static const char *TAG = IS_COORDINATOR ? "LIVE_B" : "LIVE_A";
static i2s_chan_handle_t rx, tx;
static QueueHandle_t incoming, outgoing;
static volatile bool network_up, local_talking, reply_due;
static volatile uint16_t peer = PEER_NONE;
static volatile TickType_t peer_seen, voice_seen;
static volatile bool heard_voice;
static unsigned in_flight;            /* protected by Zigbee lock */
static volatile uint32_t tx_ok, tx_fail, rx_ok, rx_drop, tx_drop;
typedef struct { uint8_t b[PACKET_BYTES]; TickType_t stamp; } packet_t;

/* The old server C file may still be built by SRC_DIRS. Keep link compatibility;
 * this firmware does not register or use the voice-note server. */
#if IS_COORDINATOR
const uint8_t *audio_get_buffer_bytes(void) { static const uint8_t silence=0xFF; return &silence; }
uint32_t audio_get_buffer_size(void) { return 0; }
bool audio_recording_ready(void) { return false; }
#endif

/* IMA ADPCM: every frame carries its own predictor and index, so a dropped
 * frame does not corrupt decoding of all following frames. Low nibble first. */
static const int step_table[89] = {
 7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,
 73,80,88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,
 449,494,544,598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,
 2066,2272,2499,2749,3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,
 7845,8630,9493,10442,11487,12635,13899,15289,16818,18500,20350,22385,
 24623,27086,29794,32767 };
static const int idx_table[16] = {-1,-1,-1,-1,2,4,6,8,-1,-1,-1,-1,2,4,6,8};
static int clamp16(int x) { return x>32767?32767:(x<-32768?-32768:x); }
static int clampidx(int x) { return x<0?0:(x>88?88:x); }
static void put16(uint8_t *p, uint16_t v) { p[0]=v&255; p[1]=v>>8; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)p[0]|((uint16_t)p[1]<<8); }
static int adpcm_apply(unsigned code, int *pred, int *idx)
{
    int step=step_table[*idx], delta=step>>3;
    if(code&4) delta+=step;
    if(code&2) delta+=step>>1;
    if(code&1) delta+=step>>2;
    *pred=clamp16(*pred+((code&8)?-delta:delta));
    *idx=clampidx(*idx+idx_table[code&15]);
    return *pred;
}
static unsigned adpcm_encode(int sample,int *pred,int *idx)
{
    int step=step_table[*idx], d=sample-*pred;
    unsigned code=0;
    if(d<0){code=8;d=-d;}
    if(d>=step){code|=4;d-=step;}
    if(d>=(step>>1)){code|=2;d-=step>>1;}
    if(d>=(step>>2))code|=1;
    adpcm_apply(code,pred,idx);
    return code;
}
static void encode_frame(packet_t *p,const int32_t *stereo,uint16_t session,uint16_t seq,int *idx)
{
    int pred=(int16_t)(stereo[0]>>16);
    p->b[0]=MAGIC; p->b[1]=VOICE;
    put16(p->b+2,session); put16(p->b+4,seq);
    put16(p->b+6,(uint16_t)(int16_t)pred);
    int index=clampidx(*idx);
    p->b[8]=(uint8_t)index;
    for(int i=0;i<FRAME_SAMPLES;i+=2){
        unsigned a=adpcm_encode((int16_t)(stereo[2*i]>>16),&pred,&index);
        unsigned b=adpcm_encode((int16_t)(stereo[2*(i+1)]>>16),&pred,&index);
        p->b[HEADER_BYTES+i/2]=(uint8_t)(a|(b<<4));
    }
    *idx=index;
    p->stamp=xTaskGetTickCount();
}
static void decode_frame(const packet_t *p,int32_t *stereo)
{
    int pred=(int16_t)get16(p->b+6),index=clampidx(p->b[8]);
    for(int i=0;i<FRAME_SAMPLES;i++){
        unsigned code=(p->b[HEADER_BYTES+i/2]>>((i&1)*4))&15;
        int v=clamp16(adpcm_apply(code,&pred,&index)*PLAY_GAIN);
        int32_t out=(int32_t)v*65536;
        stereo[2*i]=out; stereo[2*i+1]=out;
    }
}

static void init_i2s(void)
{
    /* One I2S peripheral, shared BCLK/WS, separate DIN and DOUT. Stereo slots
     * ensure a 64-clock frame for INMP441; mic is in the LEFT slot. */
    i2s_chan_config_t ch=I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO,I2S_ROLE_MASTER);
    ch.dma_desc_num=3; ch.dma_frame_num=FRAME_SAMPLES;
    ch.auto_clear_after_cb=true;
    ESP_ERROR_CHECK(i2s_new_channel(&ch,&tx,&rx));
    i2s_std_config_t cfg={
        .clk_cfg=I2S_STD_CLK_DEFAULT_CONFIG(RATE),
        .slot_cfg=I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,I2S_SLOT_MODE_STEREO),
        .gpio_cfg={.mclk=I2S_GPIO_UNUSED,.bclk=GPIO_NUM_4,.ws=GPIO_NUM_5,
                   .dout=GPIO_NUM_11,.din=GPIO_NUM_10},
    };
    cfg.slot_cfg.slot_mask=I2S_STD_SLOT_BOTH;
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx,&cfg));
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(rx,&cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(tx));
    ESP_ERROR_CHECK(i2s_channel_enable(rx));
}

/* Direct APS unicast, no application request-response and no APS ACK/retry.
 * MAC-level delivery behavior remains under the Zigbee stack. */
static bool send_packet(uint16_t dst,uint8_t *bytes,uint16_t len)
{
    if(!network_up || dst==PEER_NONE) return false;
    if(!esp_zigbee_lock_acquire(1)) return false;
    bool ok=false;
    if(in_flight<MAX_IN_FLIGHT){
        ezb_apsde_data_req_t req={
            .dst_address=EZB_ADDRESS_SHORT(dst), .src_endpoint=VOICE_EP,
            .dst_endpoint=VOICE_EP, .profile_id=EZB_AF_HA_PROFILE_ID,
            .cluster_id=VOICE_CLUSTER, .tx_options=0, .radius=2,
            .asdu_length=len, .asdu=bytes,
        };
        in_flight++;
        if(ezb_apsde_data_request(&req)==EZB_ERR_NONE) ok=true;
        else in_flight--;
    }
    esp_zigbee_lock_release();
    return ok;
}
static void aps_confirm(const ezb_apsde_data_confirm_t *c)
{
    if(c->cluster_id!=VOICE_CLUSTER || c->src_endpoint!=VOICE_EP) return;
    if(in_flight) in_flight--;
    if(c->status==0) tx_ok++; else tx_fail++;
}
static bool aps_receive(const ezb_apsde_data_ind_t *ind)
{
    if(ind->cluster_id!=VOICE_CLUSTER || ind->profile_id!=EZB_AF_HA_PROFILE_ID || ind->dst_endpoint!=VOICE_EP) return false;
    if(ind->status || !ind->asdu || ind->asdu_length<2 || ind->asdu[0]!=MAGIC) return true;
    uint8_t type=ind->asdu[1];
    uint16_t src=ind->src_address.u.short_addr;
    if(!IS_COORDINATOR && src!=0) return true;
    if(IS_COORDINATOR && src==0) return true;
    if(type!=HELLO && type!=HELLO_REPLY && (type!=VOICE || ind->asdu_length!=PACKET_BYTES)) return true;
    if(peer!=src) ESP_LOGI(TAG,"PEER READY: 0x%04x",src);
    peer=src; peer_seen=xTaskGetTickCount();
    if(type==HELLO && IS_COORDINATOR) reply_due=true;
    if(type==VOICE && !local_talking){
        packet_t p; memcpy(p.b,ind->asdu,PACKET_BYTES); p.stamp=xTaskGetTickCount();
        heard_voice=true; voice_seen=p.stamp;
        if(xQueueSend(incoming,&p,0)==pdTRUE) rx_ok++;
        else rx_drop++;
    }
    return true;
}
static bool ready(void)
{
    return network_up && peer!=PEER_NONE && (xTaskGetTickCount()-peer_seen)<pdMS_TO_TICKS(5000);
}
static void network_task(void *unused)
{
    (void)unused;
    TickType_t last_hello=0,last_report=0;
    uint32_t old_tx=0,old_rx=0,old_drop=0;
    while(1){
        TickType_t now=xTaskGetTickCount();
        if(network_up && !IS_COORDINATOR && now-last_hello>=pdMS_TO_TICKS(1000)){
            uint8_t hello[2]={MAGIC,HELLO};
            last_hello=now; (void)send_packet(0,hello,sizeof(hello));
        }
        if(network_up && IS_COORDINATOR && reply_due){
            uint8_t ack[2]={MAGIC,HELLO_REPLY};
            if(send_packet(peer,ack,sizeof(ack))) reply_due=false;
        }
        packet_t p;
        if(xQueueReceive(outgoing,&p,1)==pdTRUE){
            if(!ready() || xTaskGetTickCount()-p.stamp>pdMS_TO_TICKS(45) || !send_packet(peer,p.b,PACKET_BYTES)) tx_drop++;
        }
        now=xTaskGetTickCount();
        if(now-last_report>=pdMS_TO_TICKS(1000)){
            uint32_t t=tx_ok,r=rx_ok,d=rx_drop+tx_drop+tx_fail;
            if(t!=old_tx || r!=old_rx || d!=old_drop || local_talking)
                ESP_LOGI(TAG,"LIVE stats: APS confirms=%lu voice frames RX=%lu drops/fails=%lu (totals)",(unsigned long)t,(unsigned long)r,(unsigned long)d);
            old_tx=t;old_rx=r;old_drop=d;last_report=now;
        }
    }
}

/* Playback starts after 4 packets (or timeout for a short utterance), drops
 * stale/duplicate data, inserts silence for a missing sequence, and bounds
 * buffering. This is a simple FIFO jitter buffer, not a full reorder engine. */
static void audio_task(void *unused)
{
    (void)unused;
    int32_t mic[FRAME_SAMPLES*2], speaker[FRAME_SAMPLES*2];
    bool armed=false,playing=false,have_pending=false,have_sequence=false;
    unsigned empty=0,pressed_frames=0;
    uint16_t session=0,seq=0,play_session=0,expected=0;
    int idx=32;
    packet_t pending;
    while(1){
        size_t nr=0,nw=0;
        esp_err_t er=i2s_channel_read(rx,mic,sizeof(mic),&nr,1000);
        if(er!=ESP_OK || nr!=sizeof(mic)){ESP_LOGW(TAG,"I2S RX %d bytes=%u",er,(unsigned)nr);vTaskDelay(1);continue;}
        bool pressed=gpio_get_level(PTT)==0;
        if(!pressed){armed=true;pressed_frames=0;}
        else if(pressed_frames<3)pressed_frames++;
        bool remote_busy=heard_voice && (xTaskGetTickCount()-voice_seen)<pdMS_TO_TICKS(150);
        bool talk=armed && pressed && pressed_frames>=2 && ready() && (local_talking || !remote_busy);
        if(talk && !local_talking){
            local_talking=true;session++;seq=0;idx=32;
            xQueueReset(incoming);playing=false;have_pending=false;have_sequence=false;
            ESP_LOGI(TAG,"PTT START");
        }else if(!talk && local_talking){
            local_talking=false;ESP_LOGI(TAG,"PTT RELEASE");
        }
        memset(speaker,0,sizeof(speaker));
        if(local_talking){
            packet_t p;encode_frame(&p,mic,session,seq++,&idx);
            if(xQueueSend(outgoing,&p,0)!=pdTRUE)tx_drop++;
        }else{
            if(!playing && !have_pending && xQueuePeek(incoming,&pending,0)==pdTRUE){
                if(uxQueueMessagesWaiting(incoming)>=PREBUFFER || xTaskGetTickCount()-pending.stamp>=pdMS_TO_TICKS(60)){
                    playing=true;have_sequence=false;empty=0;ESP_LOGI(TAG,"LIVE PLAYBACK START");
                }
            }
            if(playing){
                if(!have_pending)have_pending=xQueueReceive(incoming,&pending,0)==pdTRUE;
                /* Skip stale, duplicate or out-of-order packets. */
                while(have_pending){
                    uint16_t s=get16(pending.b+2),n=get16(pending.b+4);
                    if(xTaskGetTickCount()-pending.stamp>pdMS_TO_TICKS(150) || (have_sequence && s==play_session && (int16_t)(n-expected)<0)){
                        have_pending=xQueueReceive(incoming,&pending,0)==pdTRUE;continue;
                    }
                    break;
                }
                if(have_pending){
                    uint16_t s=get16(pending.b+2),n=get16(pending.b+4);
                    if(!have_sequence || s!=play_session){play_session=s;expected=n;have_sequence=true;}
                    int16_t gap=(int16_t)(n-expected);
                    if(gap>0 && gap<=3){expected++;}
                    else{decode_frame(&pending,speaker);expected=n+1;have_pending=false;}
                    empty=0;
                }else if(++empty>=8){playing=false;have_sequence=false;ESP_LOGI(TAG,"LIVE PLAYBACK END");}
                else if(have_sequence){expected++;}
            }
        }
        er=i2s_channel_write(tx,speaker,sizeof(speaker),&nw,1000);
        if(er!=ESP_OK || nw!=sizeof(speaker))ESP_LOGW(TAG,"I2S TX %d bytes=%u",er,(unsigned)nw);
    }
}

static void commission_retry(alarm_timer_arg_t arg)
{
    esp_zigbee_lock_acquire(portMAX_DELAY);
    (void)ezb_bdb_start_top_level_commissioning(arg);
    esp_zigbee_lock_release();
}
static bool signal_handler(const ezb_app_signal_t *sig)
{
    ezb_app_signal_type_t type=ezb_app_signal_get_type(sig);
    switch(type){
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);break;
    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT:{
        ezb_bdb_comm_status_t st=*(ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig);
        if(st==EZB_BDB_STATUS_SUCCESS){
            if(ezb_bdb_is_factory_new())ezb_bdb_start_top_level_commissioning(IS_COORDINATOR?EZB_BDB_MODE_NETWORK_FORMATION:EZB_BDB_MODE_NETWORK_STEERING);
            else{network_up=true;if(IS_COORDINATOR)ezb_bdb_open_network(180);ESP_LOGI(TAG,"NETWORK REBOOT READY");}
        }else alarm_timer_schedule(commission_retry,EZB_BDB_MODE_INITIALIZATION,1000);
        break;}
    case EZB_BDB_SIGNAL_FORMATION:{
        ezb_bdb_comm_status_t st=*(ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig);
        if(st==EZB_BDB_STATUS_SUCCESS){network_up=true;ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);}
        else if(IS_COORDINATOR)alarm_timer_schedule(commission_retry,EZB_BDB_MODE_NETWORK_FORMATION,1000);
        break;}
    case EZB_BDB_SIGNAL_STEERING:{
        ezb_bdb_comm_status_t st=*(ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig);
        if(st==EZB_BDB_STATUS_SUCCESS){network_up=true;ESP_LOGI(TAG,"NETWORK READY");}
        else alarm_timer_schedule(commission_retry,EZB_BDB_MODE_NETWORK_STEERING,1000);
        break;}
    case EZB_ZDO_SIGNAL_LEAVE:
        network_up=false;peer=PEER_NONE;break;
    default:break;
    }
    return true;
}
static void zigbee_task(void *unused)
{
    (void)unused;
    esp_zigbee_config_t cfg=ESP_ZIGBEE_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(esp_zigbee_init(&cfg));
    ezb_aps_secur_enable_distributed_security(false);
    ESP_ERROR_CHECK(ezb_bdb_set_primary_channel_set(ESP_ZIGBEE_PRIMARY_CHANNEL_MASK));
    ESP_ERROR_CHECK(ezb_bdb_set_secondary_channel_set(ESP_ZIGBEE_SECONDARY_CHANNEL_MASK));
    ESP_ERROR_CHECK(ezb_app_signal_add_handler(signal_handler));
    /* Register the same HA endpoint as the original projects. Audio packets
     * are consumed by the APS indication callback before ZCL processing. */
    ezb_af_device_desc_t dev=ezb_af_create_device_desc();
    ezb_af_ep_config_t ep_cfg={.ep_id=VOICE_EP,.app_profile_id=EZB_AF_HA_PROFILE_ID,.app_device_id=0,.app_device_version=0};
    ezb_af_ep_desc_t ep=ezb_af_create_endpoint_desc(&ep_cfg);
    ezb_zcl_basic_cluster_server_config_t basic_cfg={.zcl_version=EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,.power_source=EZB_ZCL_BASIC_POWER_SOURCE_DEFAULT_VALUE};
    ezb_zcl_cluster_desc_t basic=ezb_zcl_basic_create_cluster_desc(&basic_cfg,EZB_ZCL_CLUSTER_SERVER);
    ESP_ERROR_CHECK(ezb_af_endpoint_add_cluster_desc(ep,basic));
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(dev,ep));
    ESP_ERROR_CHECK(ezb_af_device_desc_register(dev));
    ezb_apsde_data_indication_handler_register(aps_receive);
    ezb_apsde_data_confirm_handler_register(aps_confirm);
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    esp_zigbee_launch_mainloop();
    esp_zigbee_deinit();vTaskDelete(NULL);
}
void app_main(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    gpio_config_t b={.pin_bit_mask=1ULL<<PTT,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE,.pull_down_en=GPIO_PULLDOWN_DISABLE,.intr_type=GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&b));
    incoming=xQueueCreate(RX_QUEUE_LEN,sizeof(packet_t));
    outgoing=xQueueCreate(3,sizeof(packet_t));
    ESP_ERROR_CHECK(incoming && outgoing?ESP_OK:ESP_ERR_NO_MEM);
    init_i2s();
    ESP_LOGI(TAG,"ZIGBEE LIVE PTT / 8kHz / 4-bit IMA ADPCM / hold BOOT after PEER READY");
    ESP_ERROR_CHECK(xTaskCreate(zigbee_task,"zigbee",6144,NULL,5,NULL)==pdPASS?ESP_OK:ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(network_task,"voice_net",4096,NULL,4,NULL)==pdPASS?ESP_OK:ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(audio_task,"voice_i2s",6144,NULL,4,NULL)==pdPASS?ESP_OK:ESP_ERR_NO_MEM);
}
