# Dynamic Simulation Architecture
```mermaid
flowchart TD
    subgraph Browser["Browser Environment"]
        subgraph PyodideLayer["Pyodide Computational Layer"]
            SimMan[Simulation Manager] --> DynBeam[Dynamic Beam Models]
            DynBeam --> EB[Linear/Nonlinear Euler-Bernoulli]
            SimMan --> F[IVP Solver Engine]
            F --> B[Estimator]
            B --> SimMan
            G --> SimMan
            F --> SimMan
            I --> SimMan
            SimMan --> SimulationInterface["Simulation Interface"]
            
            G[Controller] --> F
            B --> G
            I[Trajectory Planner] --> G
            
        end
        
        subgraph ApplicationLayer["JavaScript Application Layer"]
            
            subgraph VisModules["Visualization Interface Modules"]
                P[Real-time Plot Coordinator]
                Q[3D Renderer Interface]
                R[Interactive Control Widgets]
                S[Animation Loop Manager]
            end
            
            subgraph UserInterface["User Input Modules"]
                ControlInterface["Control  Interface"] --> T[Communication Bridge]
                U[Parameter Update Handler]
                V[Real-time Execution Coordinator]
                W[Control Signal Router]
            end
        end
        
        subgraph FrontendLayer["Frontend Presentation Layer"]
            X[DOM Manipulation]
            Y[Event Listeners]
            AA[User Interface Components]
        end
        
        subgraph BrowserAPIs["Browser APIs"]
            BB[File API]
            EE[Canvas API]
            FF[Performance API]
            GG[Animation Frame API]
        end
    end
    
    %% Primary Data Flow (Solid arrows)
    SimulationInterface -->|Simulation Results| T
    ApplicationLayer -->|Coordinated Data| FrontendLayer
    
    %% Control Commands (Dashed arrows)
    FrontendLayer -.->|User Actions| ApplicationLayer
    T-.->|Computation Requests| SimulationInterface
    
    %% Direct Browser API Usage
    ApplicationLayer -->|Direct Calls| BrowserAPIs
    FrontendLayer -->|Direct Calls| BrowserAPIs
```

# Dynamic Simulation Approach

The general approach is to have a functional composition for the dynamic model and for the input forces.

$$
\dot{x} = S(x) + I(x,u)
$$

where $S(x)$ is the system function, where the base function is the beam model, and each other model-based functions are added to that. For example

$$
S(x) = beam(x) + grav(x) + fluid(x)
$$

where the $beam(x)$ is the base beam function, $grav(x)$ is gravity, and $fluid(x)$ is the fluid dynamic forces. The create_system_func gets passed all the other non-beam forces, making it easy to add new force functions.

A similar pattern can be used with the input function $I(x,u)$