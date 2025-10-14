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

# Simulation Manager

```mermaid
classDiagram
    class NumericalConditioner {
        -characteristic_length: float
        -characteristic_time: float
        -characteristic_mass: float
        -characteristic_force: float
        -scaling_factors: dict
        +compute_scaling_factors(beam_params: dict) dict
        +non_dimensionalize_state(state: np.ndarray) np.ndarray
        +dimensionalize_state(state_nd: np.ndarray) np.ndarray
        +non_dimensionalize_forces(forces: np.ndarray) np.ndarray
        +dimensionalize_forces(forces_nd: np.ndarray) np.ndarray
        +non_dimensionalize_time(t: float) float
        +dimensionalize_time(t_nd: float) float
        +get_scaling_report() dict
    }
    
    class SimulationManager {
        -beam_model: BeamModelInterface
        -data_exchange: DataExchangeHandler
        -file_manager: FileManager
        -rendering_engine: RenderingEngine
        -numerical_conditioner: NumericalConditioner
        -simulation_state: dict
        +initialize_simulation(config: dict) dict
        +step_simulation(dt: float) dict
        +get_current_state() dict
        +apply_forces(forces: dict) bool
        +reset_simulation() bool
        +get_available_force_registries() list
        +set_force_registry(registry_name: str) bool
        +set_numerical_conditioning(enabled: bool) bool
    }
    
    class BeamModelFactory {
        -available_models: dict
        -current_beam: IBeam
        +create_beam_model(csv_file: str, model_type: str) IBeam
        +get_available_model_types() list
        +switch_model_type(new_type: str, config: dict) bool
        +get_current_beam() IBeam
        +register_new_model_type(name: str, factory_func: callable) bool
    }
    
    class DataExchangeHandler {
        -current_timestamp: float
        -metadata: dict
        +format_state_for_js(state: np.ndarray, t: float) str
        +parse_input_from_js(json_data: str) dict
        +create_response_json(data: dict) str
        +validate_input_data(data: dict) bool
        +get_metadata() dict
        +update_timestamp() float
    }
    
    class FileManager {
        -results_df: pd.DataFrame
        -file_paths: dict
        +save_simulation_results(data: dict, filename: str) bool
        +load_beam_config(filename: str) dict
        +export_to_csv(data_type: str, filename: str) bool
        +import_from_csv(filename: str) dict
        +create_results_dataframe() pd.DataFrame
        +append_simulation_data(timestamp: float, state: dict) bool
    }
    
    class RenderingEngine {
        -quality_level: int
        -curvature_threshold: float
        -hermite_cache: dict
        +render_beam_shape(state_vector: np.ndarray, quality: int) list
        +compute_hermite_points(segment: int, resolution: int) np.ndarray
        +calculate_adaptive_resolution(curvature: float) int
        +compute_segment_curvature(segment: int, state: np.ndarray) float
        +set_quality_level(level: int) bool
        +clear_cache() bool
    }
    
    class ForceRegistryManager {
        -available_registries: dict
        -current_registry: str
        +get_registry_list() list
        +create_registry(registry_type: str) AbstractForce
        +switch_registry(registry_name: str) bool
        +get_current_forces() list
        +register_custom_force(force: AbstractForce) bool
    }
    
    SimulationManager --> BeamModelFactory
    SimulationManager --> DataExchangeHandler
    SimulationManager --> FileManager
    SimulationManager --> RenderingEngine
    SimulationManager --> ForceRegistryManager
    SimulationManager --> NumericalConditioner
    BeamModelFactory --> IBeam
    IBeam --> DynamicEulerBernoulliBeam
    
    note for SimulationManager "Main coordinator class that interfaces\nbetween JavaScript modules and\nthe existing IBeam interface system.\nManages simulation state and orchestrates\nall subsystems."
    
    note for BeamModelFactory "Factory pattern for creating different\nbeam model types (2D, 3D, Cosserat)\nwhile maintaining IBeam interface"
    
    note for RenderingEngine "Uses existing Hermite cubic spline\nfunctions with adaptive resolution\nbased on local curvature"
    
    note for NumericalConditioner "Provides non-dimensionalization for\nimproved numerical conditioning.\nAutomatic scaling based on beam\nphysical parameters."
```