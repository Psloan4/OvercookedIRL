"""A cook run by a Claude or OpenAI model, playing live beside a person.

    python -m bridge.server --p1-control actions --p1 alice --p2-bot bridge.llm:ClaudePlayer
    python -m bridge.server --p1 alice --p2-bot bridge.llm:ClaudePlayer:claude-sonnet-5-5:low
    python -m bridge.server --p1 alice --p2-bot bridge.llm:OpenAIPlayer:gpt-6.2-sol:low
    python -m bridge.host --p2-bot bridge.llm:ClaudePlayer      # person on a lab computer

    python -m bridge.llm check [MODEL] [EFFORT]   # is the key good, how fast is it
    python -m bridge.llm report [LOG]             # how the model did in a round

Claude needs `pip install anthropic` and an API key in ANTHROPIC_API_KEY (or
an `ant auth login` sign-in). OpenAI needs `pip install openai` and
OPENAI_API_KEY. A key saved for good can go in OVERCOOKED_ANTHROPIC_KEY or
OVERCOOKED_OPENAI_KEY instead, which only this game reads.

The game never waits for the model. A request runs on its own thread while the
body carries on, and the work is split in two:

  the model   decides what to do, as a short list of tasks: move an item to a
              station, or attend a station. It is asked again when the list
              runs low and when something changes (the partner clicks something
              new, an order arrives, food finishes, a task fails).
  tasks.py    carries tasks out as PICK / GOTO / PLACE, the same actions a
              clicking player has. It decides nothing about cooking. It only
                * waits for food to finish where it is before lifting it
                * gives up a task when the partner has the item, or is already
                  on the way to pick it up
                * drops the rest of the list when a task fails, and asks again

These rules are the same for every model, so differences in play come from the
model. If a request fails the body stands still until the next one works; there
is no scripted cook to fall back on, since that would score for the model.

Every request is saved in the game log, on the tick it was answered, under
obs["thinking"][player]: why it was asked, the text sent, the answer, how long
it took, the tokens, and how long the body stood idle because of it.

Files: prompt.py is what the model reads, tasks.py carries out its answers,
models.py talks to each company, and __main__.py is `check` and `report`.
"""

from bridge.llm.models import (DEFAULT_EFFORT, EFFORTS, ClaudePlayer, ModelPlayer,
                               OpenAIPlayer)
from bridge.llm.prompt import MAX_TASKS, SCHEMA, describe, instructions
from bridge.llm.tasks import TaskPlayer
