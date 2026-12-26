# Releasing dLidar

A release is a state of dLidar that goes onto a scanner. Work happens on `main`; the branch `release` holds only released states, each with a version tag. The scanner's package is built from such a tag, and dLidar reports the tag as its version (to the phone, and in every recording's `timingNNNN.json`).

```
main      ──●──●──●──●──●──●──
                ↓        ↓
release   ──────●────────●────
             v27.1a    v27.2a
```

## Version numbers

`vYY.N`, with a letter while it is not ready for production: `v27.1a` is the first release of 2027, an alpha.

| Part | Meaning |
|---|---|
| `YY` | the year the release belongs to: `27` = 2027 |
| `N` | the release of that year, counted from 1; every release, also a fix, takes the next number |
| `a` | alpha: for our own testing. Without a letter it is a normal release |

The number exists only as the git tag. The tag must be annotated (`git tag -a`); the build ignores others.

## Making a release

On the development Pi, with everything merged into `main`, reviewed and tested:

```bash
git switch release
git merge --ff-only main                   # refuses if release holds a fix that main lacks
git tag -a v27.1a -m "dLidar v27.1a: <what is new>"
installer/make_package.sh                  # builds, tests, writes installer/packages/dlidar-v27.1a-arm64.tar.gz
```

Install the package on a scanner and make a recording. If all is well, publish it:

```bash
git push dLidar release v27.1a
git switch main
```

Never move a tag that was pushed. If the release has a fault, fix it and release the next number.

**Storing the package.** Attach it to the tag as a GitHub Release (on GitHub: Releases → Draft a new release → choose the tag → add the file). There it stays next to the code it was built from. Packages are not committed to git; any of them can be built again from its tag.

## An urgent fix

When a released version needs a fix while `main` holds unfinished work:

```bash
git switch -c fix/<name> release           # fix, commit, test, architecture review
git switch release && git merge --no-ff fix/<name>
git tag -a v27.2a -m "dLidar v27.2a: <the fix>"
installer/make_package.sh                  # install it, test it
git push dLidar release v27.2a
git switch main && git merge release       # so main has the fix, and release can move forward again
```

A merge into `release` needs the architecture review's approval, like one into `main` (`tools/git-hooks/review_gate.sh`).

## A package to try something out

`installer/make_package.sh --test` packs the working tree as it is. Its version is the commit number (`4282028`, or `v27.1a-5-g4282028` after a release), with `-dirty` for uncommitted changes, so it is never mistaken for a release.
