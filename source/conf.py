# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html
import os
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import doc_variables  # noqa: E402

try:
    from sphinx_polyversion.api import load as polyversion_load
except ImportError:
    polyversion_load = None

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = 'RZ/V2H Robotic Development Kit User Manual'
copyright = '2026, Renesas Electronics Corporation'
author = 'Renesas Electronics Corporation'

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = ['myst_parser', 'sphinxcontrib.spelling', 'sphinx_copybutton', 'sphinx.ext.autodoc']

templates_path = ['_templates']
exclude_patterns = []

# -- sphinx-polyversion context ---------------------------------------------
if polyversion_load is not None:
    try:
        polyversion_load(globals())
    except Exception:
        # Keep standard Sphinx builds working outside sphinx-polyversion.
        pass

html_context: dict[str, Any] = globals().get('html_context', {})
poly_current = html_context.get('current')
poly_release = getattr(poly_current, 'name', None)
release = poly_release or os.getenv('READTHEDOCS_VERSION', os.getenv('DOCS_VERSION', '1.0'))
version = release.lstrip('v')



# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

html_theme = 'sphinx_rtd_theme'
html_static_path = ['_static']
html_copy_source = False

# Relative to html_static_path
html_css_files = ['custom.css']
html_js_files = ['version-switcher.js']

html_favicon = '../renesas_favicon.png'

# -- Options for LaTeX output --------------------------------------------------
latex_engine = 'lualatex'

latex_elements = {
    'figure_align': 'H',  # Force all figures to stay in place (no floating)
    'passoptionstopackages': r'''
\PassOptionsToPackage{svgnames}{xcolor}
''',
    'fontpkg': r'''
\usepackage{fontspec}
\setsansfont{Carlito}
\setromanfont{Caladea}
\setmonofont{DejaVu Sans Mono}
\renewcommand{\familydefault}{\sfdefault}
''',
    'preamble': r'''
\usepackage[titles]{tocloft}
\cftsetpnumwidth {1.25cm}\cftsetrmarg{1.5cm}
\setlength{\cftchapnumwidth}{0.75cm}
\setlength{\cftsecindent}{\cftchapnumwidth}
\setlength{\cftsecnumwidth}{1.25cm}
''',
    "sphinxsetup": r"""
        verbatimwrapslines=true,     % keep wrapping long lines
        verbatimcontinued=,          % hide the wrap marker
        verbatimvisiblespace=,       % also hide the little visible-space glyph before breaks
    """,
'fncychap': r'\usepackage[Bjornstrup]{fncychap}',
'printindex': r'\footnotesize\raggedright\printindex',
}

latex_documents = [
    ('index',
     'WS125_Robotic_Development_Kit_User_Manual.tex',
     r'RZ/V2H Robotic Development Kit\\User Manual',
     'Renesas Electronics Corporation',
     'manual'),
]

# Spell checker configuration
spelling_lang = 'en_US'
spelling_word_list_filename = '../spelling_wordlist.txt'
# Do not accept words just because they are importable Python modules on the
# build machine (e.g. "netplan", "cairo" on Ubuntu hosts); keep results
# identical between host and container builds.
spelling_ignore_importable_modules = False

# Copybutton configuration (keep comment lines, remove $/# prompts)
copybutton_prompt_text = r'^(?:[a-zA-Z0-9._-]+@[a-zA-Z0-9._-]+:[^$]*\$ |\$ )'
copybutton_prompt_is_regexp = True
copybutton_only_copy_prompt_lines = False
copybutton_remove_prompts = True


# -- Version variables -------------------------------------------------------
# Expand |name| tokens from doc_variables.py before each page is parsed, so
# they also work inside code blocks, literals and URLs.  scripts/convert.py
# applies the same expansion for the PDF build.

def _expand_doc_variables(app, docname, source):
    source[0] = doc_variables.expand(source[0])


def _expand_included_doc_variables(app, relative_path, parent_docname, content):
    content[0] = doc_variables.expand(content[0])


def setup(app):
    app.connect('source-read', _expand_doc_variables)
    app.connect('include-read', _expand_included_doc_variables)
