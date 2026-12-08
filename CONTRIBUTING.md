# Contributing

Thanks for helping! This project is meant to be friendly to beginners, and
that includes contributors.

## Good ways to start

- 🐛 **Report a bug:** say what you did, what you expected, and what happened. Screenshots help.
- 🤖 **Add a robot:** a new robot is just a YAML file in `robots/`, or build one in the robot editor.
- 📖 **Improve the docs:** if something confused you, it will confuse others. Fix it or open an issue.
- 🔌 **Port to a new board:** see [HARDWARE_ABSTRACTION.md](docs/HARDWARE_ABSTRACTION.md).

## Before you write code

1. Read [docs/README.md](docs/README.md) and the [roadmap](docs/ROADMAP.md).
2. For anything bigger than a bug fix, open an issue first so we can agree on the approach.
3. If your change affects architecture, write an [ADR](docs/adr/0000-template.md).

## Pull requests

- One topic per PR, on a branch (`feat/…`, `fix/…`, `docs/…`).
- Include tests, and update the docs that describe what you changed.
- Say how you tested it. For hardware changes, name the board and motor.
- Keep `legacy/v4/` unchanged.

Development setup and conventions: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).
