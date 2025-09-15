# Dynamic Simulation Architecture
```mermaid
flowchart TD
    subgraph Browser["Browser Environment"]
        subgraph PyodideLayer["Pyodide Computational Layer"]
            A[Pyodide Runtime] --> B[NumPy/SciPy Stack]
            A --> C[Continuum Robot Package]
            C --> D[Dynamic Beam Models]
            D --> E[Linear/Nonlinear Euler-Bernoulli]
            E --> F[IVP Solver Engine]
            
            G[LQR Controller] --> F
            H[MPC Controller] --> F
            I[Trajectory Planner] --> G
            I --> H
            
            J[Data Processing] --> B
            K[Export Functions] --> J
        end
        
        subgraph ApplicationLayer["JavaScript Application Layer"]
            
            subgraph VisModules["Visualization Interface Modules"]
                P[Real-time Plot Coordinator]
                Q[3D Renderer Interface]
                R[Interactive Control Widgets]
                S[Animation Loop Manager]
            end
            
            subgraph ControlInterface["Control Interface Modules"]
                T[Control Loop Timer]
                U[Parameter Update Handler]
                V[Real-time Execution Coordinator]
                W[Control Signal Router]
            end
        end
        
        subgraph FrontendLayer["Frontend Presentation Layer"]
            X[DOM Manipulation]
            Y[Event Listeners]
            Z[WebWorker Management]
            AA[User Interface Components]
        end
        
        subgraph BrowserAPIs["Browser APIs"]
            BB[File API]
            CC[IndexedDB]
            DD[WebGL API]
            EE[Canvas API]
            FF[Performance API]
            GG[Animation Frame API]
        end
    end
    
    %% Primary Data Flow (Solid arrows)
    PyodideLayer -->|Simulation Results| ApplicationLayer
    ApplicationLayer -->|Coordinated Data| FrontendLayer
    
    %% Control Commands (Dashed arrows)
    FrontendLayer -.->|User Actions| ApplicationLayer
    ApplicationLayer -.->|Computation Requests| PyodideLayer
    
    %% Direct Browser API Usage
    ApplicationLayer -->|Direct Calls| BrowserAPIs
    FrontendLayer -->|Direct Calls| BrowserAPIs
```