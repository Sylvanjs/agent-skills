# Agent Skills

A public collection of focused, reusable agent skills. Each skill lives in `skills/<skill-name>/SKILL.md` and may include supporting `references/` or `scripts/` when needed.

## Skills

| Skill | Purpose | Entry point |
| --- | --- | --- |
| Research Log | Create clear, evidence-oriented daily research and project logs | [`skills/research-log/SKILL.md`](skills/research-log/SKILL.md) |
| SLAM Demo Pipeline | End-to-end ROS 2 SLAM/Nav2 mapping, 5 cm 2D/3D demos, 1080p video, and automated QA | [`skills/slam-demo-pipeline/SKILL.md`](skills/slam-demo-pipeline/SKILL.md) |

## Use

Copy a skill directory into the skills location supported by your agent, or clone this repository and select the skill you need. Check your agent's documentation for its exact installation path and reload behavior.

## Contributing

Keep each skill narrowly scoped. Include a clear frontmatter `name` and `description`, actionable instructions, and supporting files only when they materially help the skill perform its task. Test instructions against representative requests before proposing changes.

## License

MIT. See [LICENSE](LICENSE).