
# AFC Software Architecture

## Component Overview

```mermaid
flowchart TB
    CORE["Flight Control Core"]
    API["Hardware Interfaces"]
    ESP["ESP32-S3 / ESP-IDF Adapter"]
    SIM["Desktop Simulation Adapter"]

    CORE -->|Uses| API
    ESP -.->|Implements| API
    SIM -.->|Implements| API
```
