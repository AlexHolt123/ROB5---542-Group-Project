# ROB5---542 Group Project

The shared project repository for the ROB5 542 group project.

## Getting started

Requirements:

- Python 3.11 or newer

Run the test suite:

```bash
python -m unittest discover -s tests -t . -v
```

Run the application entry point:

```bash
python -m src.index
```

## Project layout

```text
.github/       GitHub Actions, issue templates, and pull request guidance
src/           Application source code
tests/         Automated tests
docs/          Project documentation
scripts/       Development and automation scripts
public/        Static resources
```

## Branch workflow

Keep `main` stable. Create a focused branch from the latest `main` before starting work:

```bash
git switch main
git pull --ff-only origin main
git switch -c feature/short-description
```

Use `feature/`, `fix/`, `docs/`, or `chore/` prefixes. Open a pull request into `main` when the work is ready, and make sure the unittest command passes before requesting review.

## Contributing

Please keep pull requests focused, explain the reason for the change, and update relevant documentation or tests. The pull request template contains the review checklist.
