# Thesis Research Agent

Minimal local helper for the FYP topic: autonomous drones using LiDAR SLAM in GPS-denied environments.

## Use

```powershell
python thesis_research_agent.py search "LiDAR SLAM GPS-denied environments"
python thesis_research_agent.py search "IMU integration motion compensation SLAM" --arxiv
python thesis_research_agent.py cite "10.1109/MRA.2006.1638022"
python thesis_research_agent.py selfcheck
```

## Scope

- Semantic Scholar search is the primary paper source.
- CrossRef DOI lookup formats a simple IEEE-style reference.
- arXiv search is optional with `--arxiv`.
- `.env.local` keys are optional unless you later add IEEE Xplore or GitHub calls.

Skipped vector DB, CSL engine, IEEE Xplore client, and GitHub indexing until the thesis workflow actually needs them.
