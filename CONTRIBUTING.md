# Contributing to PolyBMS

Thanks for your interest. PolyBMS is battery-management firmware -- bugs can
damage cells or a pack, so contributions get a careful read.

## Declare AI vs human authorship

When you open a **pull request** or an **issue**, tell us whether it was written
by a human, written with AI assistance, or produced end to end by an AI agent.
The PR template and the issue forms have a required field for this.

We ask because we **give human-authored reports and PRs extra attention**. That
is not a ban on AI-assisted contributions -- they are welcome, and much of this
project is built with them. It is about triage: a human who hit a real problem
on real hardware, in their own words, is a signal we want to prioritize, and
knowing the origin helps us read a contribution in the right light.

Please answer honestly. "AI-assisted" means a person directed the work and
reviewed the result; "AI-authored" means an agent produced it with little or no
human review.

## Before you open a PR

- Say how you tested it: which target env (e.g. `t_2can_fd`, `m5dial`), which
  board, and what you observed. Firmware that was not run on hardware should say so.
- Never commit `src/secrets.h` (it is gitignored). Do not paste passwords, OTA
  credentials, or other secrets into issues, PRs, or logs.
- Keep output and code ASCII.
