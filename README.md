# QuadRupedDog

> Quadruped walking robot with distributed three-node architecture — Raspberry Pi brain, ESP32 real-time servo control, XIAO ESP32-S3 camera module.

## Why This Architecture

Quadruped robots that combine gait computation, computer vision, and servo control on a single microcontroller hit hard real-time limits. Python-based gait planning and OpenCV processing need milliseconds of compute headroom, while servo PWM signals demand microsecond-precision timing. Running both on one chip means either the gait loop jitters or the PWM generation stutters — neither is acceptable for stable locomotion.

This project separates concerns across three compute nodes matched to their timing requirements. The Raspberry Pi runs Python for gait generation, inverse kinematics, vision processing, and a web control interface — tasks that benefit from a full OS, floating-point math libraries, and network stack. The ESP32 handles nothing but real-time servo control: it receives joint angle commands over serial and translates them into 50Hz PWM signals via a PCA9685 driver, plus reads a BNO055 IMU at 100Hz for orientation feedback. The XIAO ESP32-S3 Sense streams camera frames over WiFi, offloading image capture I/O from the main controller.

The tradeoff is communication latency between nodes. Serial commands from Pi to ESP32 add ~1ms of overhead per update cycle. In practice this is negligible compared to the 20ms servo update period (50Hz), and the architecture guarantees that neither vision processing delays nor gait computation spikes can starve the servo timing loop.

## Architecture

### System Overview

Three compute nodes connected by serial (Pi↔ESP32) and WiFi (Pi↔XIAO). The Pi acts as the central brain — it plans, the ESP32 executes, and the XIAO observes.

```mermaid
graph LR
    subgraph PI["Raspberry Pi (Brain)"]
        GAIT["Gait Engine<br/>IK + trajectory"]
        VIS["Vision Pipeline<br/>obstacle detection"]
        WEB["Web Interface<br/>Flask + SocketIO"]
        CAL["Calibration Tool"]
    end

    subgraph ESP["ESP32 (Servo Controller)"]
        PARSE["Command Parser<br/>UART RX"]
        PCA["PCA9685 Driver<br/>I2C PWM"]
        IMU["BNO055 IMU<br/>100Hz orientation"]
    end

    subgraph XIAO["XIAO ESP32-S3 (Camera)"]
        CAM["OV2640 Camera<br/>640x480 JPEG"]
        STREAM["MJPEG Server<br/>port 81"]
    end

    GAIT -->|"ANGLES:a0,...,a11"| PARSE
    PARSE --> PCA
    PCA -->|"50Hz PWM"| SERVOS["12x Servos<br/>3 DOF x 4 legs"]
    IMU -->|"IMU:r,p,y"| GAIT
    STREAM -->|"WiFi MJPEG"| VIS
    CAM --> STREAM
    WEB -->|"velocity cmds"| GAIT

    classDef pi fill:#1a5276,stroke:#2980b9,color:#fff
    classDef esp fill:#1e8449,stroke:#27ae60,color:#fff
    classDef xiao fill:#b7950b,stroke:#f1c40f,color:#fff
    classDef hw fill:#922b21,stroke:#e74c3c,color:#fff

    class GAIT,VIS,WEB,CAL pi
    class PARSE,PCA,IMU esp
    class CAM,STREAM xiao
    class SERVOS hw
```

### Leg Kinematics

Each leg has 3 degrees of freedom. The hip joint rotates the leg laterally on the body plate. The thigh (shoulder) joint pitches the upper leg segment. The knee joint pitches the lower leg segment. Inverse kinematics computes joint angles from a desired foot position using geometric solution with law of cosines.

```mermaid
graph LR
    HIP["Hip Joint<br/>lateral rotation<br/>servo 0/3/6/9"]
    THIGH["Thigh Joint<br/>pitch, upper leg<br/>servo 1/4/7/10"]
    KNEE["Knee Joint<br/>pitch, lower leg<br/>servo 2/5/8/11"]
    FOOT["Foot<br/>contact point"]

    HIP -->|"L1 = 50mm<br/>hip offset"| THIGH
    THIGH -->|"L2 = 55mm<br/>upper leg"| KNEE
    KNEE -->|"L3 = 75mm<br/>lower leg"| FOOT

    classDef joint fill:#1a5276,stroke:#2980b9,color:#fff
    classDef end_eff fill:#922b21,stroke:#e74c3c,color:#fff
    class HIP,THIGH,KNEE joint
    class FOOT end_eff
```

### Gait State Machine

The gait controller transitions between standing and walking modes. In walking gaits, each leg cycles through stance (foot on ground, pushing backward) and swing (foot in air, moving forward) phases with configurable phase offsets.

```mermaid
stateDiagram-v2
    [*] --> STAND : power on

    STAND --> TROT : set_gait(TROT)
    STAND --> CRAWL : set_gait(CRAWL)

    TROT --> STAND : set_gait(STAND)
    TROT --> CRAWL : set_gait(CRAWL)

    CRAWL --> STAND : set_gait(STAND)
    CRAWL --> TROT : set_gait(TROT)

    state TROT {
        [*] --> trot_cycle
        trot_cycle : FL+RR swing / FR+RL stance
        trot_cycle --> trot_cycle2
        trot_cycle2 : FR+RL swing / FL+RR stance
        trot_cycle2 --> trot_cycle
    }

    state CRAWL {
        [*] --> crawl_FL
        crawl_FL : FL swings
        crawl_FL --> crawl_RR
        crawl_RR : RR swings
        crawl_RR --> crawl_FR
        crawl_FR : FR swings
        crawl_FR --> crawl_RL
        crawl_RL : RL swings
        crawl_RL --> crawl_FL
    }
```

### Software Architecture

Internal module structure for each compute node. The Pi code is organized as a Python package with submodules for each subsystem.

```mermaid
graph TB
    subgraph PI["Raspberry Pi — Python"]
        MAIN["main.py<br/>QuadrupedController"]
        RUN["run_robot.py<br/>keyboard control"]
        CFG["config.py<br/>settings"]
        MAIN --> GAIT_MOD
        MAIN --> COMM_MOD
        MAIN --> VIS_MOD
        MAIN --> WEB_MOD

        subgraph GAIT_MOD["gait/"]
            WALK["walk.py<br/>GaitGenerator"]
            IK["kinematics.py<br/>inverse kinematics"]
            WALK --> IK
        end

        subgraph COMM_MOD["communication/"]
            SB["serial_bridge.py<br/>UART protocol"]
        end

        subgraph VIS_MOD["vision/"]
            VCAM["camera.py<br/>frame capture"]
            DET["detection.py<br/>obstacle detector"]
        end

        subgraph WEB_MOD["web/"]
            SRV["server.py<br/>Flask + SocketIO"]
        end
    end

    subgraph ESP["ESP32 — C++ / PlatformIO"]
        EMAIN["main.cpp"]
        EMAIN --> EPARSE["processCommand()<br/>UART parser"]
        EMAIN --> ESERVO["setServoAngle()<br/>PCA9685 PWM"]
        EMAIN --> EIMU["updateIMU()<br/>BNO055 read"]
    end

    subgraph XIAO_NODE["XIAO ESP32-S3 — C++ / PlatformIO"]
        XMAIN["main.cpp"]
        XMAIN --> XCAM["initCamera()<br/>OV2640"]
        XMAIN --> XSTREAM["handleStream()<br/>MJPEG over WiFi"]
    end

    classDef pi fill:#1a5276,stroke:#2980b9,color:#fff
    classDef esp fill:#1e8449,stroke:#27ae60,color:#fff
    classDef xiao fill:#b7950b,stroke:#f1c40f,color:#fff

    class MAIN,RUN,CFG,WALK,IK,SB,VCAM,DET,SRV pi
    class EMAIN,EPARSE,ESERVO,EIMU esp
    class XMAIN,XCAM,XSTREAM xiao
```

### Communication Protocol

The Pi and ESP32 communicate over USB serial at 115200 baud using a text-based request/response protocol. Commands are newline-terminated ASCII strings. The ESP32 acknowledges every command or returns an error code.

```mermaid
sequenceDiagram
    participant Pi as Raspberry Pi
    participant ESP as ESP32

    Pi->>ESP: STATUS\n
    ESP-->>Pi: STATUS:IMU=OK,SERVOS=12

    Pi->>ESP: ANGLES:0.00,30.00,-60.00,...\n
    ESP-->>Pi: OK:ANGLES

    Pi->>ESP: GETIMU\n
    ESP-->>Pi: IMU:1.23,-0.45,178.90

    Pi->>ESP: LEG:0,0.00,30.00,-60.00\n
    ESP-->>Pi: OK:LEG

    Pi->>ESP: CALIBRATE:3,92.50\n
    ESP-->>Pi: OK:CALIBRATE

    Pi->>ESP: CENTER\n
    ESP-->>Pi: OK:CENTER

    Note over Pi,ESP: 115200 baud, newline-delimited<br/>~1ms per command round-trip
```

### Data Flow

A complete control cycle from user input through mechanical output and optional visual feedback.

```mermaid
graph LR
    USER["User<br/>Web UI / keyboard"] -->|"velocity cmd"| GAIT["Gait Engine"]
    GAIT -->|"foot trajectories"| IK["Inverse Kinematics"]
    IK -->|"12 joint angles"| SERIAL["Serial TX"]
    SERIAL -->|"ANGLES:...\n"| PARSER["ESP32 Parser"]
    PARSER --> PCA["PCA9685"]
    PCA -->|"PWM signals"| SERVO["Servos move legs"]
    XIAO_CAM["XIAO Camera"] -->|"MJPEG / WiFi"| VISION["Vision Pipeline"]
    VISION -->|"obstacle info"| GAIT
    ESP_IMU["BNO055 IMU"] -->|"IMU:r,p,y"| GAIT

    classDef hot fill:#922b21,stroke:#e74c3c,color:#fff
    classDef normal fill:#1a5276,stroke:#2980b9,color:#fff

    class SERIAL,PARSER,PCA,SERVO hot
    class USER,GAIT,IK,VISION,XIAO_CAM,ESP_IMU normal
```

## Hardware BOM

| Component | Model | Qty | Role |
|-----------|-------|-----|------|
| SBC | Raspberry Pi 4/5 | 1 | Brain — gait, vision, web UI |
| MCU | ESP32-DevKitC | 1 | Real-time servo control + IMU |
| Camera MCU | XIAO ESP32-S3 Sense | 1 | Camera streaming over WiFi |
| PWM Driver | PCA9685 16-ch I2C | 1 | Drives all 12 servos |
| IMU | BNO055 9-DOF | 1 | Orientation feedback |
| Servos | Standard hobby servos (50Hz, 500-2500μs) | 12 | 3 DOF per leg × 4 legs |
| Power Supply | 5V regulated, ≥5A | 1 | Servo power |
| Logic Level | 3.3V↔5V (if needed) | 1 | Pi↔ESP32 UART level match |
| Frame | 3D-printed or laser-cut | 1 | Robot chassis |

## Mechanical Design

Four-legged robot with 3 degrees of freedom per leg. Body dimensions: 140mm (front-to-rear) × 80mm (left-to-right) between hip joints. Each leg consists of a hip segment (50mm offset), thigh (55mm), and shin (75mm), giving a total leg reach of approximately 130mm. Default standing height is 80mm from ground to shoulder axis.

Servo mounting: hip servos mount flat on the body plate for lateral rotation, thigh and knee servos mount perpendicular for pitch motion. Right-side servos are direction-mirrored in firmware.

## Software Stack

### Raspberry Pi (Python)

- **Gait Engine** (`gait/walk.py`) — Trot and crawl gait patterns with configurable phase offsets, cycle time, step length/height, and duty factor. Maintains a phase clock and generates per-leg foot trajectories each tick.
- **Inverse Kinematics** (`gait/kinematics.py`) — Geometric 3-DOF IK solver using law of cosines. Computes hip, thigh, and knee angles from desired foot positions. Includes forward kinematics for verification.
- **Communication** (`communication/serial_bridge.py`) — Threaded serial bridge over USB/UART at 115200 baud. Sends angle commands, parses IMU responses, supports callbacks for asynchronous IMU updates.
- **Vision** (`vision/`) — OpenCV-based obstacle detection using Canny edge detection and contour analysis. Camera module supports USB cameras, Pi Camera, and MJPEG WiFi streams from the XIAO. Autonomous obstacle avoidance adjusts velocity based on detected obstacle distance and direction.
- **Web Interface** (`web/server.py`) — Flask + Flask-SocketIO server with a touch-friendly mobile control UI. D-pad for movement, gait selector, real-time IMU telemetry display. WebSocket-based for low-latency control.
- **Calibration** (`calibrate.py`) — Interactive terminal tool for zeroing servo positions. Adjust each servo ±1°/±5°, set center offsets, export offset array for ESP32 firmware.

### ESP32 (C++ / PlatformIO)

- **Servo Controller** — PCA9685 I2C PWM driver at address 0x40. Converts angle commands to pulse widths (500-2500μs) with per-servo direction mirroring and calibration offsets. 12 channels mapped to 4 legs × 3 joints.
- **Command Parser** — Serial RX loop with 256-byte buffer. Parses newline-terminated ASCII commands (ANGLES, SERVO, LEG, CENTER, GETIMU, CALIBRATE, STATUS). Returns OK/ERR acknowledgements.
- **IMU Interface** — BNO055 9-DOF IMU over I2C at address 0x28. Reads Euler angles at 100Hz. Sends roll/pitch/yaw on request.

### XIAO ESP32-S3 (C++ / PlatformIO)

- **Camera Module** — OV2640 sensor with PSRAM buffer. Captures VGA (640×480) JPEG frames. Serves MJPEG stream on port 81 via HTTP WebServer. Single-frame snapshot endpoint at `/capture`.

## Getting Started

### Prerequisites

- Raspberry Pi 4/5 with Python 3.9+
- PlatformIO CLI (`pip install platformio`)
- Hardware assembled and wired per pin mapping below

### 1. Flash the ESP32

```bash
cd esp32_servo_controller
pio run --target upload
pio device monitor  # verify "Ready!" message
```

### 2. Flash the XIAO Camera

Edit `xiao_camera/src/main.cpp` — set `WIFI_SSID` and `WIFI_PASSWORD` for your network.

```bash
cd xiao_camera
pio run --target upload
pio device monitor  # note the IP address printed on connect
```

### 3. Set Up the Raspberry Pi

```bash
cd raspberry_pi
sudo bash setup_pi.sh
source venv/bin/activate
```

### 4. Calibrate Servos

```bash
cd raspberry_pi
python calibrate.py
```

Use the interactive tool to find center offsets for each servo, then update the `SERVO_OFFSETS` array in `esp32_servo_controller/src/main.cpp`.

### 5. Run

```bash
# Keyboard control (no camera)
python run_robot.py

# Full controller with camera and web UI
python main.py

# Test mode (no hardware)
python main.py --test-mode --no-camera
```

### 6. Web Interface

Open a browser on the same network:

```
http://<raspberry-pi-ip>:5000
```

## Wiring

### Pi ↔ ESP32 (USB Serial)

Connect the ESP32 to the Pi via USB cable. The ESP32 firmware uses `Serial` (USB CDC), so no GPIO wiring is needed for communication.

For hardware UART (alternative):

| Pi Pin | Direction | ESP32 Pin | Signal |
|--------|-----------|-----------|--------|
| GPIO14 (TX) | → | GPIO16 (RX2) | Serial command TX |
| GPIO15 (RX) | ← | GPIO17 (TX2) | Serial response RX |
| GND | — | GND | Common ground |

### ESP32 ↔ PCA9685 + BNO055 (I2C)

| ESP32 Pin | Signal | Target |
|-----------|--------|--------|
| GPIO21 | SDA | PCA9685 SDA, BNO055 SDA |
