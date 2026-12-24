# Repository tree

Maintained source layout (local secrets, caches, and generated build output are omitted; the compressed recorded dataset is included for Pages export):

```text
mosaic/
├── .github/
│   ├── ISSUE_TEMPLATE/
│   │   ├── bug_report.md
│   │   └── feature_request.md
│   ├── workflows/
│   │   ├── python.yml
│   │   ├── native.yml
│   │   ├── frontend.yml
│   │   └── pages.yml              # Static real-data site deployment
│   └── PULL_REQUEST_TEMPLATE.md
├── configs/scenarios/             # Eight scripted YAML scenarios (D1–D6, S1–S2)
├── convex/
│   ├── _generated/                # Checked-in Convex TypeScript bindings
│   ├── experiments.ts             # Experiment functions and validators
│   ├── experiments.test.ts        # Convex function tests
│   └── schema.ts                  # Convex table definitions
├── cpp/
│   ├── include/mosaic/            # C++ interfaces
│   ├── src/                       # Geometry, collision, uncertainty, bindings
│   └── tests/                     # Native unit tests
├── docs/                          # Architecture, evaluation, integrations, methods
├── deploy/
│   └── evaluation-data.tar.gz    # Compressed recorded campaign for Pages export
├── python/
│   ├── mosaic_common/             # Contracts, geometry, logging, Convex, Sentry
│   ├── mosaic_sim/                # Dynamics, environment, synthetic sensors
│   ├── mosaic_perception/         # Observation processing
│   ├── mosaic_fusion/             # Multi-sensor fusion
│   ├── mosaic_tracking/           # Association and Kalman tracking
│   ├── mosaic_world_model/        # Object state, memory, occlusion
│   ├── mosaic_prediction/         # Motion hypotheses and uncertainty
│   ├── mosaic_risk/               # Risk assessment and decisions
│   ├── mosaic_planning/           # Candidate trajectories and costs
│   ├── mosaic_control/            # PID and pure-pursuit control
│   ├── mosaic_safety/             # Independent monitor and fallback
│   └── mosaic_eval/               # CLI, metrics, lifecycle, Daytona adapter
├── schemas/                       # Versioned JSON data contracts
├── scripts/                       # Evaluation, schema, benchmark, Pages export
│   └── build_pages_site.py        # Generates static responses from real recordings
├── tests/
│   ├── fixtures/                  # Small checked-in test data
│   ├── python/                    # Unit, integration, and adapter tests
│   └── integration/               # Vertical-slice tests
├── web/
│   ├── assets/                    # Vehicle artwork and browser favicon
│   ├── src/                       # Browser application and replay helpers
│   ├── tests/                     # Replay-time and projection tests
│   └── server.py                  # Local read-only data/API server
├── .env.example                   # Placeholders only
├── AGENTS.md                      # Repository-specific agent constraints
├── CLAUDE.md                      # Contributor tool instructions
├── CHANGELOG.md
├── CODE_OF_CONDUCT.md
├── CONTRIBUTING.md
├── LICENSE
├── PRIVACY.md
├── README.md
├── SECURITY.md
├── hackathon.md                   # Project context and original scope
├── package.json                   # Convex development/test commands
├── package-lock.json
├── pyproject.toml                 # Python package, dependencies, tooling
└── vitest.config.mts              # Convex test setup
```

Historical data remains under the local `outputs/` directory. It is ignored because the current baselines, evaluations, and audits total roughly 600 MB. No output files are deleted by this repository policy.
