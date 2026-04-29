# Codex Automation Pack for semantic 2.5D ROS 2 project

This pack contains:
- `.codex/prompts/00_*.md` through `.codex/prompts/12_*.md`
- `.codex/AUTOMATION_PREAMBLE.md`
- `scripts/run_codex_chain.sh`
- `scripts/run_codex_one.sh`
- `scripts/run_codex_critical_first.sh`
- `scripts/codex_project_status.sh`
- `.codex/config/config.toml.example`

Default target repository:

```bash
/home/uki/Masaüstü/2.5d
```

## Install into the repository

From the extracted pack directory:

```bash
rsync -av . "/home/uki/Masaüstü/2.5d/"
cd "/home/uki/Masaüstü/2.5d"
chmod +x scripts/run_codex_chain.sh scripts/run_codex_one.sh scripts/run_codex_critical_first.sh scripts/codex_project_status.sh
```

## Dry-run selected prompts

```bash
cd "/home/uki/Masaüstü/2.5d"
scripts/run_codex_chain.sh --dry-run --to 03
```

## Run only the critical first chain

```bash
cd "/home/uki/Masaüstü/2.5d"
scripts/run_codex_critical_first.sh
```

This runs:
1. `00_repository_audit`
2. `01_controlled_worlds`
3. `02_oracle_detector`
4. `03_semantic_fusion`

## Run one prompt

```bash
scripts/run_codex_one.sh 03
```

## Run the full chain

```bash
scripts/run_codex_chain.sh --from 00 --to 12
```

## Optional model override

```bash
CODEX_MODEL=gpt-5.5 scripts/run_codex_chain.sh --to 03
```

## Logs

Each run creates:

```bash
.codex/logs/run_YYYYMMDD_HHMMSS/
```

Use:

```bash
scripts/codex_project_status.sh
```
