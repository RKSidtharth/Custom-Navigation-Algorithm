"""Optional per-context event sink for live search inspection."""
from contextvars import ContextVar

sink = ContextVar("search_event_sink", default=None)
