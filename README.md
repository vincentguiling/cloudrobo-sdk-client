# CloudRobo Client

The full bundle requires Python >=3.10; individual legacy packages retain their own requirements.

CloudRobo command-line tool and Python SDK for Huawei Cloud's Embodied Intelligence Platform (CloudRobo) - resource management and task orchestration.

[中文文档](README_CN.md)

## Features

- **Asset Management**: Manage lifecycle of models, datasets, and algorithms
- **Data Processing**: Create and monitor data processing tasks (cleaning, format conversion, etc.)
- **Model Training**: Submit and monitor training tasks (pre-training, fine-tuning, simulation reinforcement learning)
- **Inference Service**: Deploy and manage model inference services
- **Robot Management**: Register robots and export device certificates
- **Task Dispatch**: Execute embodied intelligence tasks on robots
- **Workspace Management**: Manage resource-isolated workspaces
- **Resource Management**: Query resource quotas and resource pools
- **Data Plane SDK**: Robot-side Zenoh data plane client (optional)
- **Data Ingestion**: Upload local data to OBS with optional Zenoh progress reporting

## Installation

### For Users (Recommended)

Install from PyPI:

```bash
pip install hw-cloudrobo-client
```

After installation, the `cloudrobo` CLI tool is ready to use.

### For Developers

Install from source (requires git):

```bash
git clone <repository-url>
cd cloudrobo-client
pip install -r requirements-dev-editable.txt
```

This installs all sub-packages and the repository-only ingestion mock tool in editable mode. Code changes take effect immediately.

## Quick Start

### 1. Configure Authentication

```bash
# Configure Huawei Cloud AK/SK (automatically encrypted)
cloudrobo config set ak your-access-key sk your-secret-key

# Configure region
cloudrobo config set region cn-southwest-2
```

Or use environment variables:

```bash
export HUAWEI_CLOUD_AK="your-access-key"
export HUAWEI_CLOUD_SK="your-secret-key"
export CLOUDROBO_REGION="cn-southwest-2"
```

### 2. View Available Commands

```bash
cloudrobo --help
```

### 3. Example: List Workspaces

```bash
cloudrobo workspace list
```

## Teleop (Remote Operation)

The operator runtime ships with the `hw-cloudrobo-r2c[teleop]` extra and is
exposed through the `cloudrobo r2c teleop` command group:

```bash
pip install "hw-cloudrobo-r2c[teleop]"

# VR device (default): serves the WebXR HUD page + /ws; B/Y controls the session
cloudrobo r2c teleop gateway --port 8000

# Mock device (no headset): offsets the robot's state/current end-effector pose
cloudrobo r2c teleop mock

# Cloud-connected (bundle) mode: the credential bundle drives the cloud session
cloudrobo r2c teleop gateway --bundle <cert-config.zip>

# Diagnostics
cloudrobo r2c teleop bench --seconds 20
cloudrobo r2c teleop wsdriver --port 8000
cloudrobo r2c teleop state-inspect --endpoint tcp/127.0.0.1:7447
cloudrobo r2c teleop cloud-cmd start --session <id>
```

**Requirements**: Python >= 3.10 (3.12 recommended); Windows / Linux / macOS
(eclipse-zenoh native bindings are published for all three); a reachable
Zenoh router for local mode (`zenohd --listen tcp/0.0.0.0:7447`) or a platform
credential bundle for cloud-connected (bundle) mode. See
[the teleop operator guide](packages/cloudrobo-r2c/docs/design/r2c-teleop.md)
for input sources, mappings and the operator workflow.

Robot side is unchanged: `cloudrobo r2c client --robot-config ...`.

## Documentation

| Document | Description |
|----------|-------------|
| [Installation Guide](docs/installation.md) | System requirements, installation methods, authentication configuration |
| [Quick Start](docs/quickstart.md) | Get started in 5 minutes |
| [Architecture](docs/architecture.md) | Architecture principles, public interfaces, development guidelines |
| [Environment Variables](docs/env.md) | Environment variable configuration |

Each functional module's documentation is maintained by its respective package:

| Package | Description | Documentation |
|---------|-------------|---------------|
| cloudrobo-core | Core SDK + CLI Framework | [docs/](packages/cloudrobo-core/docs/index.md) |
| cloudrobo-asset | Asset Management | [docs/](packages/cloudrobo-asset/docs/index.md) |
| cloudrobo-dataset | Dataset Processing | [docs/](packages/cloudrobo-dataset/docs/index.md) |
| cloudrobo-train | Model Training | [docs/](packages/cloudrobo-train/docs/index.md) |
| cloudrobo-infer | Inference Service | [docs/](packages/cloudrobo-infer/docs/index.md) |
| cloudrobo-robot | Robot Management | [docs/](packages/cloudrobo-robot/docs/index.md) |
| cloudrobo-dispatch | Task Dispatch | [docs/](packages/cloudrobo-dispatch/docs/index.md) |
| cloudrobo-workspace | Workspace Management | [docs/](packages/cloudrobo-workspace/docs/index.md) |
| cloudrobo-resource | Resource Management | [docs/](packages/cloudrobo-resource/docs/index.md) |
| cloudrobo-r2c | Data Plane SDK (Zenoh, heavy optional dependencies) | [docs/](packages/cloudrobo-r2c/docs/index.md) |
| cloudrobo-ingestion | Cross-platform local data uploads and progress reporting | [docs/](packages/cloudrobo-ingestion/docs/index.md) |

## Project Structure

This project uses a Monorepo architecture where each functional module is an independent package:

```
cloudrobo-client/
├── packages/                    # Independent functional packages
│   ├── cloudrobo-core/          # Core SDK + CLI framework
│   ├── cloudrobo-asset/         # Asset management
│   ├── cloudrobo-dataset/       # Dataset processing
│   ├── cloudrobo-train/         # Model training
│   ├── cloudrobo-infer/         # Inference service
│   ├── cloudrobo-robot/         # Robot management
│   ├── cloudrobo-dispatch/      # Task dispatch
│   ├── cloudrobo-workspace/     # Workspace management
│   ├── cloudrobo-resource/      # Resource management
│   ├── cloudrobo-r2c/           # Data Plane SDK
│   └── cloudrobo-ingestion/     # Local data ingestion and progress reporting
├── tools/ingestion-mock/         # Developer-only foreground tests (not published)
├── docs/                        # Project-level documentation
└── pyproject.toml               # Aggregate installation configuration
```

## Testing

```bash
# Run all tests
python -m pytest tests/ packages/ tools/ingestion-mock/tests/ -v

# Run tests for a single package
python -m pytest packages/cloudrobo-asset/tests/ -v
```

## License

Apache License 2.0
