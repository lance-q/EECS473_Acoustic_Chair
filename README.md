# EECS473_Acoustic_Chair

## Development Workflow

> **Important:** Please do not develop directly on `main` or merge unfinished features into `main`.

Development should follow this workflow:

1. Develop and test each module independently on its own branch.
2. Once a module passes its standalone tests, merge it into the corresponding larger subsystem branch.
3. Perform integration testing on the subsystem branch before merging further.
4. Only merge into `main` after the complete system has been integrated and tested.

```mermaid
flowchart TD
    A[Microphone]
    B[Air Pressure Sensor]
    C[Pump & Valve]
    D[Transducer Array]
    E[Piezo Sensor]
    F[Headrest Subsystem]
    G[Main]

    A --> F
    B --> F
    C --> F

    F --> G
    D --> G
    E --> G
```
