"""The Claude and OpenAI players: keys, connecting, and one request each."""

from __future__ import annotations

import hashlib
import importlib
import json
import os

from bridge.llm.prompt import SCHEMA, instructions
from bridge.llm.tasks import TaskPlayer, error_text

DEFAULT_EFFORT = "low"
# "none" is no thinking, where the model allows it. "default" sends no effort
# at all, for models that don't take one.
EFFORTS = ("none", "minimal", "low", "medium", "high", "xhigh", "max", "default")

REQUEST_TIMEOUT = 20.0  # s before a request is given up on


class ModelPlayer(TaskPlayer):
    """What the players below share: options, connecting, and explaining a
    refused key. Each asks for the same thing in its own API's terms."""

    company = package = key_name = key_start = default_model = ""
    needs_key = True        # False if the package can sign in another way

    def __init__(self, name, *options):
        options = list(options)
        self.effort = options.pop() if options and options[-1] in EFFORTS \
            else DEFAULT_EFFORT
        self.model = ":".join(options) or self.default_model    # ids can have colons
        self.label = self.model
        self.instructions = instructions()
        try:
            self.api = importlib.import_module(self.package)
        except ImportError:
            raise SystemExit(f"The {self.company} player needs the {self.package} "
                             f"package: pip install {self.package}")
        # The usual variable wins. The game's own name is for a key saved for
        # good: under the usual one, other programs would find and use it too.
        for self.key_from in (self.key_name, self.saved_name()):
            key = os.environ.get(self.key_from) or ""
            if key:
                break
        self.key = key
        if self.needs_key and not key:
            raise SystemExit(self._no_key())
        if not all("!" <= c <= "~" for c in key):       # can't even be sent
            raise SystemExit(f"The key in {self.key_from} can't be right: "
                             f"{self.key_trouble(key)}.")
        self.client = self.connect()
        self._look_up()
        super().__init__(name)

    def connect(self):
        """The package's client. No retries: by the time one came back the
        kitchen would have moved on. The next request is made from the new
        state instead."""
        raise NotImplementedError

    @classmethod
    def saved_name(cls) -> str:
        """OVERCOOKED_ANTHROPIC_KEY, OVERCOOKED_OPENAI_KEY"""
        return "OVERCOOKED_" + cls.key_name.replace("_API", "")

    def _no_key(self) -> str:
        return (f"The {self.company} player needs your API key in the "
                f"{self.key_name} or {self.saved_name()} environment variable. "
                "If you just saved it, close this terminal's window (all of "
                "VS Code, if it's in there) and open it again.")

    def _look_up(self):
        """Look the model up before the game starts: a bad key or model name
        shows now rather than mid-round, and the slow first connection is
        out of the way."""
        api = self.api
        try:
            self.client.models.retrieve(self.model)
        except (api.AuthenticationError, api.PermissionDeniedError,
                api.BadRequestError) as e:
            why = error_text(e)
            if "scope" in why.lower():
                # A restricted key may be allowed to ask but not to look
                # models up. The first request will tell.
                print(f"[{self.label}] couldn't look the model up ({why}); going on")
                return
            hint = self.key_trouble(self.key)
            raise SystemExit(f"{self.company} turned the key in {self.key_from} down.\n"
                             f"  {self.company} says: {why}"
                             + (f"\n  Likely cause: {hint}" if hint else ""))
        except api.NotFoundError:
            raise SystemExit(f"{self.company} has no model {self.model!r} for this key.")
        except api.APIError as e:
            raise SystemExit(f"Can't reach {self.company}: {type(e).__name__}: {error_text(e)}")

    def key_trouble(self, key) -> str | None:
        """What looks wrong with the key, if anything. Never quotes it."""
        if not key:
            return None
        if "your" in key.lower() or "..." in key:
            return "it is still the example text, not a real key"
        if any(c.isspace() for c in key):
            return "it has a space or line break in it"
        if not all("!" <= c <= "~" for c in key):
            return (f"it has a character no key has, and is {len(key)} long. "
                    "Ctrl+V doesn't paste at a hidden prompt; right-click does")
        if key[0] in "\"'<" or key[-1] in "\"'>":
            return "it has quote marks or brackets inside it"
        for other in (ClaudePlayer, OpenAIPlayer):      # the longer start first
            if key.startswith(other.key_start):
                if other.company != self.company:
                    return f"it is a key for {other.company}, not {self.company}"
                break
        else:
            return (f"{self.company} keys start with {self.key_start}, "
                    "and this one doesn't")
        if len(key) < 40:
            return f"it is only {len(key)} characters long, so part of it may be missing"
        return None

    def info(self) -> dict:
        """For the log header."""
        return {"model": self.model, "effort": self.effort,
                "prompt": hashlib.sha256(self.instructions.encode()).hexdigest()[:16]}


class ClaudePlayer(ModelPlayer):
    """bridge.llm:ClaudePlayer[:MODEL][:EFFORT]"""

    company, package = "Anthropic", "anthropic"
    key_name, key_start = "ANTHROPIC_API_KEY", "sk-ant-"
    default_model = "claude-haiku-5-5"      # the small, fast one
    needs_key = False                       # `ant auth login` works too
    # How each model that can do without thinking is told to. The others
    # always think; low effort is their fastest setting.
    NO_THINKING = {"claude-haiku-5-5": {"type": "disabled"},
                   "claude-sonnet-5-5": {"type": "between_tools"}}

    def connect(self):
        if self.effort == "minimal" or (self.effort == "none"
                                        and self.model not in self.NO_THINKING):
            raise SystemExit(f"{self.model} doesn't take effort {self.effort!r}; "
                             "low is the fastest it has.")
        return self.api.Anthropic(api_key=self.key or None, timeout=REQUEST_TIMEOUT, max_retries=0)

    def _look_up(self):
        try:
            super()._look_up()
        except TypeError:       # how the package says it found no key or sign-in
            raise SystemExit(self._no_key())

    def call(self, text):
        config = {"format": {"type": "json_schema", "schema": SCHEMA}}
        extra = {}
        if self.effort == "none":
            extra["thinking"] = self.NO_THINKING[self.model]
            config["effort"] = "low"
        elif self.effort != "default":
            config["effort"] = self.effort
        # No fallback model for refusals: its play would be logged as this one's.
        r = self.client.messages.create(
            model=self.model,
            max_tokens=4000,
            # The fixed part is cached, which makes it cheaper and quicker to read.
            system=[{"type": "text", "text": self.instructions,
                     "cache_control": {"type": "ephemeral"}}],
            messages=[{"role": "user", "content": text}],
            output_config=config,
            **extra)
        said = "".join(b.text for b in r.content if b.type == "text")
        if r.stop_reason != "end_turn" or not said:
            raise RuntimeError(f"stopped early: {r.stop_reason}")
        u = r.usage
        cached = u.cache_read_input_tokens or 0
        details = u.output_tokens_details
        # input_tokens leaves cached text out here; OpenAI's count has it in.
        return json.loads(said), {
            "input": u.input_tokens + cached + (u.cache_creation_input_tokens or 0),
            "cached": cached, "output": u.output_tokens,
            "reasoning": details.thinking_tokens if details else 0}


class OpenAIPlayer(ModelPlayer):
    """bridge.llm:OpenAIPlayer[:MODEL][:EFFORT]"""

    company, package = "OpenAI", "openai"
    key_name, key_start = "OPENAI_API_KEY", "sk-"
    default_model = "gpt-6-luna"            # the small, fast one

    def connect(self):
        return self.api.OpenAI(api_key=self.key, timeout=REQUEST_TIMEOUT, max_retries=0)

    def call(self, text):
        extra = {} if self.effort == "default" else {"reasoning": {"effort": self.effort}}
        r = self.client.responses.create(
            model=self.model,
            instructions=self.instructions,
            input=text,
            text={"format": {"type": "json_schema", "name": "plan",
                             "strict": True, "schema": SCHEMA}},
            max_output_tokens=4000,
            store=False,
            **extra)
        if r.status != "completed" or not r.output_text:
            why = getattr(r.incomplete_details, "reason", None) or "no text"
            raise RuntimeError(f"{r.status}, {why}")
        u = r.usage
        usage = {} if u is None else {
            "input": u.input_tokens, "cached": u.input_tokens_details.cached_tokens,
            "output": u.output_tokens,
            "reasoning": u.output_tokens_details.reasoning_tokens}
        return json.loads(r.output_text), usage
