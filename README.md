# Zigbee-Based Wireless Audio Messaging System Using ESP32-H2

## Overview

This project implements a bidirectional wireless audio communication system using two ESP32-H2 development boards communicating through Zigbee, without requiring internet or cellular infrastructure.

The project was developed in three stages, progressing from conventional store-and-forward audio messaging to optimized compressed audio messaging and finally to real-time push-to-talk (PTT) voice communication.

The final prototype enables either node to transmit and receive live audio using half-duplex communication.

## Hardware Components

- 2 × ESP32-H2 development boards
- 2 × INMP441 I2S digital microphones
- 2 × MAX98357A I2S audio amplifiers
- 2 × 8 Ω, 2 W speakers
- Onboard BOOT buttons for push-to-talk control
- Breadboard and jumper wires
- USB power supplies

## Software and Development Environment

- Visual Studio Code
- ESP-IDF v5.5.4
- ESP Zigbee SDK
- C programming language
- FreeRTOS
- I2S standard driver
- Zigbee APS communication
- Custom μ-law and IMA ADPCM audio encoding and decoding

## Project Development

### Stage 1 — Store-and-Forward Audio Messaging

The initial implementation records a voice message using an INMP441 digital microphone, stores the audio in memory, and transmits it over Zigbee using a chunk-based request-response mechanism.

The receiving node reconstructs the complete message before playback through the MAX98357A audio amplifier.

| Parameter | Specification |
|---|---|
| Sampling rate | 16 kHz |
| Audio format | 16-bit PCM |
| Recording duration | 2 seconds |
| Audio data size | 64,000 bytes |
| Audio bitrate | 256 kbps |
| Application chunk size | 256 bytes |
| Number of chunks | 250 |
| Baseline transfer time | Approximately 36.3 seconds |

### Stage 2 — Optimized Audio Messaging

The second development stage reduces audio data size and transmission overhead through a lower sampling frequency, μ-law companding, larger application chunks and firmware optimization.

| Parameter | Specification |
|---|---|
| Sampling rate | 8 kHz |
| Audio format | 8-bit μ-law |
| Recording duration | 5 seconds |
| Audio data size | 40,000 bytes |
| Audio bitrate | 64 kbps |
| Application chunk size | 1024 bytes |
| Number of chunks | 40 |
| Average transfer time | 13.42 seconds |
| Digital playback gain | 3× |

### Stage 3 — Real-Time Push-to-Talk Communication

The final implementation replaces complete-message transfer with continuous audio streaming using direct Zigbee APS communication and IMA ADPCM compression.

Both nodes are equipped with a microphone and speaker. Pressing and holding the onboard BOOT button initiates voice transmission. Releasing the button returns the node to listening mode.

The firmware incorporates packet sequencing, bounded queues, jitter buffering, missing-frame handling and digital playback amplification.

## Final System Specifications

| Parameter | Specification |
|---|---|
| Microcontroller | ESP32-H2 |
| Wireless protocol | Zigbee / IEEE 802.15.4 |
| Communication mode | Bidirectional half-duplex |
| User interface | Push-to-talk |
| Sampling frequency | 8 kHz |
| Audio compression | 4-bit IMA ADPCM |
| Encoded audio bitrate | 32 kbps |
| Samples per frame | 120 |
| Frame duration | 15 ms |
| Encoded audio payload | 60 bytes |
| Packet metadata | 9 bytes |
| Application packet size | 69 bytes |
| Digital playback gain | 6× |
| Wireless transmission | Direct APS unicast |

## System Architecture

```text
Transmitting Node

Voice Input
    |
INMP441 Digital Microphone
    |
I2S Audio Reception
    |
ESP32-H2
    |
IMA ADPCM Encoding
    |
Packet Formation
    |
Zigbee Wireless Transmission
    |
Zigbee Wireless Reception
    |
Receive Queue / Jitter Buffer
    |
IMA ADPCM Decoding
    |
Digital Gain
    |
I2S Audio Transmission
    |
MAX98357A Amplifier
    |
Speaker

Receiving Node
```

The transmission direction reverses when the other node activates its push-to-talk button.

## Hardware Pin Configuration

The following connections are used on both audio nodes.

| ESP32-H2 | INMP441 | MAX98357A |
|---|---|---|
| 3.3 V | VDD | — |
| 5 V | — | VIN |
| GND | GND and L/R | GND and GAIN |
| GPIO4 | SCK / BCLK | BCLK |
| GPIO5 | WS | LRC |
| GPIO10 | SD | — |
| GPIO11 | — | DIN |
| GPIO9 | Onboard BOOT / PTT | — |

The speaker is connected across the SPK+ and SPK− outputs of the MAX98357A amplifier.

## Network Configuration

| Node | Zigbee Role | Firmware |
|---|---|---|
| Board A | Router | data_consumer |
| Board B | Coordinator | data_producer |

The coordinator establishes the Zigbee network, while the router joins the network. In the final implementation, both nodes support audio transmission and reception regardless of their Zigbee network roles.

## Performance and Optimization Results

### Store-and-Forward Transfer Performance

| Development Stage | Transfer Time |
|---|---:|
| Original PCM implementation | Approximately 36.3 s |
| Firmware delay and logging optimization | 33.10 s |
| μ-law compression with 256-byte chunks | Approximately 20 s |
| μ-law compression with 512-byte chunks | 14.89 s |
| μ-law compression with 1024-byte chunks | 13.42 s |

### Audio Bitrate Comparison

| Audio Encoding | Bitrate | Reduction from Original |
|---|---:|---:|
| 16-bit PCM at 16 kHz | 256 kbps | — |
| 8-bit μ-law at 8 kHz | 64 kbps | 75% |
| 4-bit IMA ADPCM at 8 kHz | 32 kbps | 87.5% |

### Major Engineering Achievements

- Increased stored-message duration from 2 seconds to 5 seconds.
- Reduced stored-message transfer time by approximately 63%.
- Reduced encoded audio bitrate by 87.5%.
- Implemented bidirectional real-time voice communication.
- Replaced request-response audio transfer with direct APS streaming.
- Implemented jitter buffering and missing-frame handling.
- Improved speaker output through digital playback amplification.
- Integrated microphone and speaker functionality on both nodes.

## Repository Structure

```text
Zigbee-Wireless-Audio-Messaging-ESP32H2/
|
|-- data_producer/
|   Original producer firmware
|
|-- data_consumer/
|   Original consumer firmware
|
|-- Real_Time_PTT/
|   |-- data_producer/
|   |   Final coordinator firmware
|   |
|   |-- data_consumer/
|       Final router firmware
|
|-- README.md
```

## Operating Instructions

1. Build and flash the producer firmware onto the coordinator board.
2. Build and flash the consumer firmware onto the router board.
3. Connect both boards to USB power.
4. Press RESET to initialize the boards.
5. Allow the Zigbee network to establish communication.
6. Press and hold the BOOT button on either node to transmit voice.
7. Release the BOOT button to return to listening mode.

## Project Status

The prototype successfully demonstrates bidirectional live voice communication over Zigbee.

Audio acquisition, compression, wireless transmission, decompression and speaker playback are integrated into the final firmware.

The system operates in half-duplex mode and requires manual RESET following power-on.

## Future Improvements

- Improve automatic startup reliability.
- Extend wireless communication range.
- Develop multi-node Zigbee mesh communication.
- Improve packet-loss handling and audio quality.
- Optimize end-to-end communication latency.
- Introduce battery-powered operation.
- Develop a compact PCB and protective enclosure.
- Implement communication status indicators.
- Evaluate alternative audio compression techniques.

## Academic Information

**Institution:** COMSATS University Islamabad

**Department:** Electrical Engineering

**Course:** EEE-342 — Microprocessor Systems and Interfacing

**Project Type:** Complex Engineering Project (CEP)

**Semester:** Fall 2026

**Instructor:** Mr. Raheel Ahmad

## Project Team

| Name | Registration Number | Role |
|---|---|---|
| Hassan Shinwari | FA24-BEE-105 | Team Lead |
| Abdullah Dar | FA24-BEE-034 | Team Member |

## References and Third-Party Resources

- [Espressif ESP-IDF](https://github.com/espressif/esp-idf)
- [ESP Zigbee SDK](https://github.com/espressif/esp-zigbee-sdk)
- [ESP32-H2 Documentation](https://www.espressif.com/en/products/socs/esp32-h2)
- [FreeRTOS](https://www.freertos.org/)
- [ITU-T G.711 Audio Coding Standard](https://www.itu.int/rec/T-REC-G.711)
- [RFC 3551 — IMA ADPCM Audio Coding](https://datatracker.ietf.org/doc/rfc3551/)
- [MAX98357A Product Documentation](https://www.analog.com/en/products/max98357a.html)
- INMP441 manufacturer datasheet

Espressif SDK examples, manufacturer documentation and AI-assisted development and debugging tools were used during project development.
