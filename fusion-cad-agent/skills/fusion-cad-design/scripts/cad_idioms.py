"""
Backwards-compatible re-export shim for `cad_sdk`.

New scripts should import `cad_sdk as sdk` directly; legacy scripts importing
`cad_idioms` transparently receive all upgraded, rule-enforcing verbs.
"""

from cad_sdk import *  # noqa: F401,F403
