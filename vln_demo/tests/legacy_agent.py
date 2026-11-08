"""Skip tests of the legacy self-run agent when its SDK is not installed.

run_harness.sh / agent_harness.agent drive the model through the openai-agents
package, installed only in .venv-agent. The current Codex + MCP navigation does
not use it, so the default test environment (.venv-codex) lacks it.
"""
import importlib.util
import unittest

HAS_AGENTS = importlib.util.find_spec("agents") is not None
REASON = "legacy run_harness.sh agent: needs the openai-agents package (.venv-agent)"
requires_agents = unittest.skipUnless(HAS_AGENTS, REASON)


def skip_module_without_agents():
    """Call before importing the legacy agent; skips the whole module instead of failing it."""
    if not HAS_AGENTS:
        raise unittest.SkipTest(REASON)
