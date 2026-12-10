# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""mkdocs hook: links from docs/ into the source tree (../src/..., ../benchmarks/...) work on GitHub
but not on the site; point them at the repository on GitHub."""
import re

REPO = 'https://github.com/Avnish2105/stride-lo'
_LINK = re.compile(r'\]\(\.\./([^)#\s]+)(#[^)\s]*)?\)')


def on_page_markdown(markdown, page, config, files):
    def repl(m):
        path, anchor = m.group(1), m.group(2) or ''
        kind = 'tree' if path.endswith('/') or '.' not in path.rsplit('/', 1)[-1] else 'blob'
        return f']({REPO}/{kind}/main/{path}{anchor})'
    return _LINK.sub(repl, markdown)
