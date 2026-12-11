"""Single source of truth for version strings used in the documentation.

Write ``|name|`` in any .rst file, including code blocks, inline literals
and URLs, and it is replaced with the value below before the page is
parsed.  Both the Sphinx build (``conf.py``) and the PDF pipeline
(``scripts/convert.py``) apply the same replacement.

Only the names defined here are replaced; any other ``|...|`` text is left
untouched.  The replacement is plain text, so a value that changes length
also shifts the alignment of fixed-width text (for example ASCII boxes)
around it.
"""

import re

KERNEL_VERSION = "6.18.20"

DOC_VARIABLES = {
    # Upstream Linux kernel version, e.g. 6.18.20
    "kernel_version": KERNEL_VERSION,
    # ``uname -r`` of the standard and PREEMPT_RT kernels
    "kernel_release": f"{KERNEL_VERSION}-rzv2h-rdk",
    "kernel_release_rt": f"{KERNEL_VERSION}-rzv2h-rdk-rt",
    # Branch of https://github.com/renesas-rdk/linux-rz used by this release
    "kernel_branch": f"ubuntu/rz-v2h-rdk-v{KERNEL_VERSION}",
}

_PATTERN = re.compile(
    r"\|(" + "|".join(re.escape(name) for name in DOC_VARIABLES) + r")\|"
)


def expand(text):
    """Replace every ``|name|`` defined in DOC_VARIABLES within *text*."""
    return _PATTERN.sub(lambda m: DOC_VARIABLES[m.group(1)], text)
