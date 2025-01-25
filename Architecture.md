# Dynamic Simulation Architecture
```mermaid
flowchart TD
    subgraph Backend
        A[Flask Server] --> B[Socket.IO]
        A --> C[REST API]
        H[Beam Models] --> J[Dynamic Models]
        J --> K[Initial Value Problem Solver]
        K --> A
        A --> K
    end
    
    subgraph Frontend
        D[React App] --> E[Three.js/React Three Fiber]
        D --> F[Recharts/D3]
        D --> I[UI Components]
        B <-->|WebSocket| G[Socket.io Client]
        C <-->|HTTP| D
        G --> E
        G --> F
        I --> A
    end
```