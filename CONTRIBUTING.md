# Contributing to AirMouse Sim (`Team-v4`)

Thank you for contributing to the **NIDAR** autonomous indoor search-and-rescue drone simulation! To keep `staging` and `main` stable, every change moves through a gated **CI/CD pipeline** with automated checks and AI code review.

---

## CI/CD Pipeline Overview

```text
Feature Branch (feat/*)
   │
   ▼  Open Pull Request
[staging] ◄─── CodeRabbit Review (.coderabbit.yaml)
   │      ◄─── Validate XML, YAML & Python (ci.yml)
   │      ◄─── ROS 2 Humble Build & Test (ci.yml)
   │           (on failure, CI posts a sticky error comment on the PR)
   ▼  Merge after all checks pass
Staging Stability Verify (staging-verify.yml)
   │  (clean colcon build + installed share asset verification)
   ▼  Open Promotion PR (staging -> main)
[main]    ◄─── Verify PR Origin is staging (main-guard.yml)
          ◄─── CodeRabbit + CI Checks re-run
```

| Workflow / Config | Trigger | Purpose |
| :--- | :--- | :--- |
| `.coderabbit.yaml` | PR opened / updated on `staging` or `main` | Runs automated incremental code review (ignores `build/`, `install/`, `log/`, `*.pgm`). |
| `.github/workflows/ci.yml` | `pull_request` → `staging`, `main` | Validates Python/XML/SDF/YAML syntax, builds `airmouse_sim` in ROS 2 Humble, runs `colcon test`, and posts/updates a collapsible error comment directly on the PR if anything fails. |
| `.github/workflows/staging-verify.yml` | `push` → `staging` (and manual dispatch) | Post-merge integration check verifying clean build and installed package layout (`launch/`, `models/`, `worlds/`). |
| `.github/workflows/main-guard.yml` | `pull_request` → `main` | Blocks PRs into `main` unless they originate from `staging` (or carry the `hotfix` label). |

---

## Step-by-Step Contribution Workflow

### 1. Branch from `staging`
Always create a feature or fix branch off `staging` (never commit directly to `staging` or `main`):

```bash
git checkout staging
git pull origin staging
git checkout -b feat/your-feature-name
```

### 2. Follow Repository Rules
- **Never commit build artifacts:** `build/`, `install/`, `log/`, `__pycache__/`, and `*.egg-info/` are ignored via `.gitignore`.
- **Keep paths relative:** Do not hardcode personal home directories in scripts, docs, or configs.
- **Formatting standards:** ROS 2's `ament_flake8` and `ament_pep257` enforce:
  - Single quotes (`'...'`) for strings
  - Max line length of **99 characters**
  - Google-style import sorting (stdlib, blank line, third-party)

### 3. Run Local Checks Before Pushing

#### On Ubuntu 22.04 (ROS 2 Humble)
```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select airmouse_sim
source install/setup.bash
colcon test --packages-select airmouse_sim
colcon test-result --verbose
```

#### Direct Linter Check (All Platforms)
```bash
ament_flake8 src/airmouse_sim && ament_pep257 src/airmouse_sim
```

### 4. Auto-Format Python Files (Optional)
If `ament_flake8` flags quote style, spacing, or line lengths, run [Ruff](https://docs.astral.sh/ruff/):

```bash
ruff check --select I --fix src/airmouse_sim/
ruff format --line-length=99 --config "format.quote-style = 'single'" src/airmouse_sim/
```

### 5. Open a Pull Request to `staging`
1. Push your branch:
   ```bash
   git push origin feat/your-feature-name
   ```
2. Open a Pull Request targeting **`staging`** (not `main`).
3. Wait for **CodeRabbit**, **Validate XML, YAML & Python**, and **ROS 2 Humble Build & Test** to finish.
4. If a CI job fails, check the collapsible error comment posted directly on your PR, push a fix to your branch, and CI will cancel the outdated run and re-verify automatically (deleting the error comment once green).

### 6. Promoting `staging` → `main`
1. After merging into `staging`, confirm **Staging Stability Verify** passes under the **Actions** tab.
2. Open a PR from **`staging` → `main`**.
3. Once **Verify PR Origin is staging** (`main-guard.yml`), CI checks, and CodeRabbit pass, merge into `main`.

> **Hotfixes:** For urgent production/competition fixes targeting `main` directly, apply the `hotfix` label to the PR so `main-guard.yml` permits it.