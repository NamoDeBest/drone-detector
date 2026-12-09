# Versioning

This project uses **Semantic Versioning** from git tags:

```
vMAJOR.MINOR.PATCH
```

The latest tag is the source of truth. Every commit runs a post-commit hook
that auto-selects the next version and creates the tag:

| Commit message contains | Bump |
|---|---|
| `BREAKING CHANGE`, or `type!:` | **major** |
| `feat:` / `feature:` | **minor** |
| anything else | **patch** |

Examples:

```bash
git commit -m "feat: add SDR bearing camera pointing"   # 0.2.0 -> 0.3.0
git commit -m "fix: correct camera orientation"          # 0.3.0 -> 0.3.1
git commit -m "feat!: change dashboard API"              # 0.3.1 -> 1.0.0
```

Override the automatic choice for one commit:

```bash
VERSION_BUMP=major git commit -m "rewrite camera control"
```

## Commands

```bash
python3 tools/version.py current --tag
python3 tools/version.py next --bump auto --message-file /tmp/msg
python3 tools/version.py autotag
```

`VERSION` is generated locally and is intentionally ignored by git.

## Hooks

The repo uses a tracked hooks directory:

```bash
git config core.hooksPath hooks
```

- `hooks/post-commit` creates the next `vX.Y.Z` tag.
- There is no VERSION staging hook; tags are canonical.

The upstream `antsdr_dji_droneid/` clone is intentionally ignored because it
is its own git repository (and has its own upstream history).
