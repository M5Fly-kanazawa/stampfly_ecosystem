"""
Back end of `sf dashboard`: one experiment definition, run and judged on the SILS
`sf dashboard` の処理部: 1 つの実験の定義を SILS で実行し、合否を判定する

experiment.py  the definition of an experiment, its limits, its SILS scenario
judge.py       reading a flight-log bundle and judging it
workspace.py   source fingerprint, code changes, the fix worktree
engine.py      the jobs the page starts: check, fix, adopt
server.py      the page and its API, for this PC only
"""
