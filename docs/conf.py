# Copyright (c) 2026 Chair for Design Automation, TUM
# Copyright (c) 2026 Munich Quantum Software Company GmbH
# All rights reserved.
#
# SPDX-License-Identifier: MIT
#
# Licensed under the MIT License

"""Sphinx configuration file."""

from __future__ import annotations

import shutil
import subprocess
import sys
from importlib import metadata
from pathlib import Path
from typing import TYPE_CHECKING

import pybtex.plugin
from docutils import nodes
from pybtex.style.formatting.unsrt import Style as UnsrtStyle
from pybtex.style.template import field, href
from sphinx import addnodes

if TYPE_CHECKING:
    from pybtex.database import Entry
    from pybtex.richtext import HRef
    from sphinx.application import Sphinx


try:
    version = metadata.version("mqt.scpd")
except ModuleNotFoundError:
    msg = "mqt.scpd must be installed to build the documentation"
    raise ModuleNotFoundError(msg) from None

# Filter git details from version
release = version.split("+")[0]

project = "MQT SCPD"
author = "Chair for Design Automation, TUM & Munich Quantum Software Company"
language = "en"
project_copyright = "2026 Chair for Design Automation, TUM & 2026 Munich Quantum Software Company"

master_doc = "index"

templates_path = ["_templates"]
html_css_files = ["custom.css"]

extensions = [
    "autoapi.extension",
    "breathe",
    "myst_nb",
    "sphinx_copybutton",
    "sphinx_design",
    "sphinx_llm.txt",
    "sphinx.ext.autodoc",
    "sphinx.ext.intersphinx",
    "sphinx.ext.napoleon",
    "sphinx.ext.viewcode",
    "sphinxcontrib.bibtex",
    "sphinxext.opengraph",
]

source_suffix = [".rst", ".md"]

exclude_patterns = [
    "_build",
    # Breathe also renders every child on its parent namespace page.
    "api/cpp/namespace/namespacemqt.rst",
    "api/cpp/namespace/namespacemqt_1_1scpd.rst",
    ".ipynb_checkpoints",
    "**/.ipynb_checkpoints",
    "**.jupyter_cache",
    "**jupyter_execute",
    "Thumbs.db",
    ".DS_Store",
    ".env",
    ".venv",
]

pygments_style = "colorful"

intersphinx_mapping = {
    "python": ("https://docs.python.org/3", None),
    "numpy": ("https://numpy.org/doc/stable/", None),
    "qiskit": ("https://docs.quantum.ibm.com/api/qiskit", None),
    "mqt": ("https://mqt.readthedocs.io/stable", None),
    "ddsim": ("https://mqt.readthedocs.io/projects/ddsim/stable", None),
    "qmap": ("https://mqt.readthedocs.io/projects/qmap/stable", None),
    "core": ("https://mqt.readthedocs.io/projects/core/stable", None),
    "syrec": ("https://mqt.readthedocs.io/projects/syrec/stable", None),
}

myst_enable_extensions = [
    "amsmath",
    "colon_fence",
    "substitution",
    "deflist",
    "dollarmath",
]
myst_substitutions = {
    "version": version,
}
myst_heading_anchors = 3

# -- Options for {MyST}NB ----------------------------------------------------

nb_execution_mode = "cache"
nb_execution_raise_on_error = True


class CDAStyle(UnsrtStyle):
    """Custom style for including PDF links."""

    def format_url(self, _e: Entry) -> HRef:  # ruff:ignore[no-self-use]
        """Format URL field as a link to the PDF.

        Returns:
            The formatted URL field.
        """
        url = field("url", raw=True)
        return href()[url, "[PDF]"]


pybtex.plugin.register_plugin("pybtex.style.formatting", "cda_style", CDAStyle)

bibtex_bibfiles = ["lit_header.bib", "refs.bib"]
bibtex_default_style = "cda_style"

copybutton_prompt_text = r"(?:\(\.?venv\) )?(?:\[.*\] )?\$ "
copybutton_prompt_is_regexp = True
copybutton_line_continuation_character = "\\"

modindex_common_prefix = ["mqt.scpd."]

autoapi_dirs = ["../python/mqt"]
autoapi_python_use_implicit_namespaces = True
autoapi_root = "api"
autoapi_add_toctree_entry = False
autoapi_ignore = [
    "*/flatbuffers/*",
]
autoapi_options = [
    "members",
    "show-inheritance",
    "show-module-summary",
]
autoapi_keep_files = True
add_module_names = False
toc_object_entries_show_parents = "hide"
python_use_unqualified_type_names = True
napoleon_google_docstring = True
napoleon_numpy_docstring = False

breathe_projects = {"mqt.scpd": "_build/doxygen/xml"}
breathe_default_project = "mqt.scpd"

# These identifiers come from the C standard library or the generated FlatBuffers headers
# excluded by Doxygen. Some of the headers import FlatBuffers types with using declarations.
nitpick_ignore_regex = [
    ("cpp:identifier", r"u?int(8|16|32|64)_t|SIZE_MAX"),
    ("cpp:identifier", r"flatbuffers(::.*)?"),
    ("cpp:identifier", r"AssignmentT|CapacityPlanT|ChipT|ConfigT|CorridorRoutingT|GlobalRoutingT|DCoord|Point"),
]

# -- Options for HTML output -------------------------------------------------

html_theme = "furo"
html_static_path = ["_static"]
html_theme_options = {
    "light_logo": "mqt_dark.png",
    "dark_logo": "mqt_light.png",
    "source_repository": "https://github.com/munich-quantum-toolkit/scpd/",
    "source_branch": "main",
    "source_directory": "docs/",
    "navigation_with_keys": True,
}


def build_cpp_api(app: Sphinx) -> None:
    """Generate the C++ API reference files.

    Raises:
        FileNotFoundError: If Doxygen is missing from PATH.
    """
    doxygen = shutil.which("doxygen")
    if doxygen is None:
        msg = "Doxygen is required to build the C++ API reference"
        raise FileNotFoundError(msg)

    source = Path(app.srcdir)
    xml = breathe_projects[breathe_default_project]
    (source / xml).parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([doxygen, "Doxyfile"], cwd=source, check=True)  # ruff: ignore[subprocess-without-shell-equals-true]
    subprocess.run(  # ruff: ignore[subprocess-without-shell-equals-true]
        [sys.executable, "-m", "breathe.apidoc", "-o", "api/cpp", "-m", "-f", "-g", "namespace", xml],
        cwd=source,
        check=True,
    )


def render_inline_signatures(_app: Sphinx, doctree: nodes.document, _docname: str) -> None:
    """Keep inline C++ types such as exception names in the Markdown reference."""
    for signature in doctree.findall(addnodes.desc_inline):
        signature.replace_self(nodes.literal(text=signature.astext()))


def setup(app: Sphinx) -> None:
    """Generate the C++ API alongside the Sphinx site."""
    if app.tags.has("sphinx_llm_markdown"):
        app.connect("doctree-resolved", render_inline_signatures)
    else:
        app.connect("builder-inited", build_cpp_api)
