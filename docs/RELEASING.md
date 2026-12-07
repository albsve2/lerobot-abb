# Releasing

A release is two steps. The first can be done at any time, also while the repository
is private. The second makes the package public on PyPI and cannot be undone: a
version number, once uploaded, can never be uploaded again, even after deleting it.

## One-time setup

1. **PyPI account** at https://pypi.org, with two-factor authentication.
2. **Trusted publisher** (PyPI > Your account > Publishing > Add a new pending
   publisher), so that GitHub can publish without a stored token:
   - PyPI project name: `lerobot_robot_abb`
   - Owner: `albsve2`, repository: `lerobot-abb`
   - Workflow name: `pypi.yml`
   - Environment name: `pypi`
3. **GitHub environment** (repository > Settings > Environments > New environment):
   `pypi`. Add yourself as a required reviewer, so that every PyPI upload waits for a
   click.
4. Optional, for a dry run: the same on https://test.pypi.org.

## Step 1: GitHub release

1. Update the version in `pyproject.toml` and `CITATION.cff` (version and
   `date-released`), and move the entries under *Unreleased* in `CHANGELOG.md` to the
   new version.
2. Commit, push and wait for the tests to pass.
3. Tag and push the tag:
   ```
   git tag -a v0.1.0 -m "v0.1.0"
   git push origin v0.1.0
   ```
4. The `release` workflow checks that the tag matches the version, builds the package
   and creates the GitHub release with the wheel and source archive attached.

A dataset recorded with this version can now point to it, for example in its dataset
card: `lerobot-abb v0.1.0, https://github.com/albsve2/lerobot-abb/releases/tag/v0.1.0`.

## Step 2: PyPI (public)

Only when publishing is approved.

1. Actions > `pypi` > Run workflow. Under *Use workflow from*, pick the tag (`v0.1.0`),
   not `main`.
2. Approve the run when GitHub asks (the `pypi` environment).
3. Check: `pip install lerobot-robot-abb==0.1.0` in a fresh environment, then
   `python -c "import lerobot_robot_abb; print(lerobot_robot_abb.__version__)"`.

## Building by hand

```
pip install build twine
python -m build
twine check dist/*
```

The distribution name keeps its underscores (`lerobot_robot_abb`): LeRobot finds
plugins by that exact name and imports it as a module. `pip install lerobot-robot-abb`
finds it anyway, since PyPI treats `-` and `_` as the same.
