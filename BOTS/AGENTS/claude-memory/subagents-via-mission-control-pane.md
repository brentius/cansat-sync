---
name: subagents-via-mission-control-pane
description: On CANSAT the user watches subagents in their mission-control Agents pane and wants delegation done through fresh Agent spawns
metadata:
  node_type: memory
  type: feedback
  originSessionId: 42eada0c-e445-4d8b-9bb9-8f248c27c574
  modified: 2026-10-13T21:51:25.245Z
---

On 2026-10-09, mid-way through a long autonomous CANSAT session, the user wrote "use subagents if necessary!!!!!" and later "continue, using the subagents control panel mod". The mod is their own local plugin at `C:\Users\b_yee23\.claude\mods\mission-control` (an Agents pane with one card per subagent: model, effort, tokens, cost, time, and a progress bar that follows the subagent's own todo list).

**Why:** they want parallel work visible and steerable in that pane, and they had already pushed twice for more delegation.

**How to apply:** on this project, delegate separable work early with the Agent tool rather than doing everything inline, give each spawn a clear short `description` (it is the card title), and ask each subagent to keep a short todo list updated. The pane hooks `agent.spawn`, so my interpretation is that a fresh spawn shows as a card while resuming an old agent with SendMessage may not.

Model choice: the project's AGENTS.md (as of 2026-10-09) says Sonnet for Claude subagents unless the user asks otherwise. Later the same day, after two Sonnet helpers were cut off by usage limits, the user wrote "forget sonnet agents, if you think it'd work better use opus agents at a lower setting". I read that as permission to use Opus at reduced effort (I used medium) for helpers on this project; AGENTS.md was not edited to match, so re-read it and ask if the two still disagree.

On 2026-10-10 the user's session brief said to disregard the Sonnet rule and use Opus helpers where they give better results for fewer tokens. I then launched two Opus helpers without setting `effort`, and a few minutes in the user wrote "for Opus subagents, limit it to high/medium at most". So: always pass `effort` explicitly on an Opus spawn here, `medium` or `high`, never higher and never unset (I stopped and relaunched the two that had no cap; my reading is that the default was higher than they wanted to pay for).

Helpers on this project are often killed mid-task by usage limits and report nothing. Check their output files on disk before relaunching: twice a "failed" helper had left nearly finished code and results.

On 2026-10-13 I started a review with four Sonnet helpers (following AGENTS.md, which still says Sonnet), and a few minutes in the user wrote, unprompted, "you can use opus subagents on a lower setting if you think that'll work better". That is the fourth session with the same steer, so my reading is that it is a standing preference: on this project pick Opus at medium (or high) for helpers that need judgement, such as maths or code review, and keep Sonnet for mechanical recomputation and document cross-referencing, without waiting to be told. AGENTS.md was still not edited.

Also on 2026-10-13 all five helpers were refused when they tried to Write a `findings.md` report ("Subagents should return findings as text, not write report files"); scripts and logs in the scratch folder were allowed. So ask helpers to return findings in their final message and to save only scripts and output logs to disk; do not ask for a report file.

On 2026-10-11 the user's session brief again said to disregard the Sonnet rule and use Opus helpers where they give better results for fewer tokens (AGENTS.md still says Sonnet). That day the whole session hit the usage limit with four Opus/high helpers plus a long main thread: one helper finished all its code, tests and results but died before its report and left the literal text `RESULTS_PLACEHOLDER` in its wiki page; another died minutes after launch. So after any helper stops without a report, grep its documents for placeholders and fill them from its result files, and tell a relaunched helper to save its deliverable early and in small completed steps. My interpretation: three background helpers at once is about the ceiling here when the main thread is also doing heavy work.
