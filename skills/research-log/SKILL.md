---
name: research-log
description: Create or update clear, evidence-oriented daily research and project logs. Use when capturing experiments, reading notes, implementation progress, decisions, findings, blockers, or next steps in a dated Markdown log.
---

# Research Log

Help the user keep a concise, traceable record of research and project work.

## Workflow

1. Identify the relevant date and project or research topic. Use `YYYY-MM-DD` for the log filename (`logs/YYYY-MM-DD.md`) unless the user specifies another established location or timezone.
2. Check whether the dated log already exists before creating it. Preserve existing notes; append or update only the requested material and avoid replacing the file wholesale.
3. Organize the entry into focus, work completed, findings, decisions, open questions or blockers, and next steps. Omit sections that are irrelevant.
4. Separate direct observations and sourced facts from interpretations or hypotheses. Record relevant links, artifact paths, experiment identifiers, or commits when provided.
5. Do not invent results, citations, owners, dates, or decisions. Use a clear placeholder or ask for missing information when it affects correctness.
6. Keep the writing compact and actionable. Use checkboxes for concrete follow-up actions.
7. Avoid recording credentials, access tokens, or unnecessary personal or confidential information. If the repository's visibility is unknown, do not assume it is private.

## Entry template

```markdown
# Research & Project Log — YYYY-MM-DD

## Focus
- **Project / topic:** [Name]
- **Objective for today:** [Objective]

## Work completed
- [Task, experiment, reading, or implementation]

## Findings
- **Observation:** [Evidence or result]
- **Interpretation:** [What it may mean]
- **Sources / artifacts:** [Links or paths]

## Decisions
- [Decision and rationale]

## Open questions / blockers
- [Question, risk, or dependency]

## Next steps
- [ ] [Action]
```