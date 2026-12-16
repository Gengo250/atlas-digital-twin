# ATLAS documentation

Start with the [architecture](architecture.md): it shows every component, who owns which decision and how data
flows. Then go to the page for the part you are working on.

```mermaid
flowchart LR
    arch["architecture.md<br/>the whole system"]
    subgraph how["How each part works"]
        sim["simulation"]
        rt["routing"]
        ft["fleet-traffic"]
        pc["perception"]
        op["operations"]
        rec["recording"]
    end
    subgraph use["Running and using it"]
        dev["development"]
        dep["deployment"]
        ug["user-guide"]
        demo["demo"]
        ts["troubleshooting"]
    end
    ref["reference/protocol"]
    val["validation"]
    arch --> how
    arch --> use
    how --> ref
    how --> val
```

## Start here

| Page | For |
|---|---|
| [Architecture](architecture.md) | components, ownership, data flows, safety layers, design decisions, repository map |
| [Development guide](guides/development.md) | the `atlas.sh` task runner, ports, day-to-day tips |
| [Deployment guide](guides/deployment.md) | requirements, first install, configuration, network exposure |

## How each part works

| Page | Covers |
|---|---|
| [Simulation](subsystems/simulation.md) | the Gazebo-free lite engine, robots, workers and forklifts, LiDAR, battery, the compiled scene, the campus map |
| [Routing](subsystems/routing.md) | the campus route graph, A* / Dijkstra, coordinate registration, how missions get their route, replanning |
| [Fleet traffic](subsystems/fleet-traffic.md) | stations and narrow corridors, yielding to people and forklifts, deadlock resolution, the command guard |
| [Perception](subsystems/perception.md) | the eleven cameras, render worker, YOLO26n, tracking, ground projection, occupancy, restrictions, dataset and model |
| [Operations](subsystems/operations.md) | PostgreSQL, events, alerts, history, replay, users and roles, configuration, scenarios, metrics |
| [Recording](subsystems/recording.md) | raw ROS recording with Mosaico |

## Using it

| Page | For |
|---|---|
| [User guide](guides/user-guide.md) | the 3D twin and the operations console, by profile |
| [Demonstration](guides/demo.md) | a scripted 30-minute demo through scenarios A–J |
| [Troubleshooting](guides/troubleshooting.md) | symptoms, causes and fixes |

## Reference and evidence

| Page | For |
|---|---|
| [Protocol](reference/protocol.md) | REST and WebSocket contracts of the Gateway and the perception service |
| [Validation](validation.md) | tests, acceptance scenarios, measurements, requirements matrix, known gaps |
| [History](history.md) | how the project was built, phase by phase, and where each former document went |

Media used by the main README (trailer, preview, screenshots) is in [`media/`](media).
