[![PyPI](https://img.shields.io/pypi/v/mqt.scpd?logo=pypi&style=flat-square)](https://pypi.org/project/mqt.scpd/)
![OS](https://img.shields.io/badge/os-linux%20%7C%20macos%20%7C%20windows-blue?style=flat-square)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg?style=flat-square)](https://opensource.org/licenses/MIT)
[![CI](https://img.shields.io/github/actions/workflow/status/munich-quantum-toolkit/scpd/ci.yml?branch=main&style=flat-square&logo=github&label=ci)](https://github.com/munich-quantum-toolkit/scpd/actions/workflows/ci.yml)
[![CD](https://img.shields.io/github/actions/workflow/status/munich-quantum-toolkit/scpd/cd.yml?style=flat-square&logo=github&label=cd)](https://github.com/munich-quantum-toolkit/scpd/actions/workflows/cd.yml)
[![Documentation](https://img.shields.io/readthedocs/mqt-scpd?logo=readthedocs&style=flat-square)](https://mqt.readthedocs.io/projects/scpd)
[![codecov](https://img.shields.io/codecov/c/github/munich-quantum-toolkit/scpd?style=flat-square&logo=codecov)](https://codecov.io/gh/munich-quantum-toolkit/scpd)

<p align="center">
  <a href="https://mqt.readthedocs.io">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-banner-dark.svg" width="90%">
      <img src="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-banner-light.svg" width="90%" alt="MQT Banner">
    </picture>
  </a>
</p>

# MQT SCPD - A physical design tool for superconducting quantum chips

A physical design tool for superconducting quantum chips developed as part of
the [_Munich Quantum Toolkit (MQT)_](https://mqt.readthedocs.io). It currently
supports automated port assignment and routing under special technology
constraints of superconducting quantum technologies.

<p align="center">
  <a href="https://mqt.readthedocs.io/projects/scpd">
  <img width=30% src="https://img.shields.io/badge/documentation-blue?style=for-the-badge&logo=read%20the%20docs" alt="Documentation" />
  </a>
</p>

## Key Features

> [!NOTE]
> MQT SCPD is still under development. This section will be expanded in the
> future.

If you have any questions, feel free to create a
[discussion](https://github.com/munich-quantum-toolkit/scpd/discussions) or an
[issue](https://github.com/munich-quantum-toolkit/scpd/issues) on
[GitHub](https://github.com/munich-quantum-toolkit/scpd).

## Contributors and Supporters

The _[Munich Quantum Toolkit (MQT)](https://mqt.readthedocs.io)_ is developed by
the [Chair for Design Automation](https://www.cda.cit.tum.de/) at the
[Technical University of Munich](https://www.tum.de/) and supported by
[MQSC](https://mq.sc). Among others, it is part of the
[Munich Quantum Software Stack (MQSS)](https://www.munich-quantum-valley.de/research/research-areas/mqss)
ecosystem, which is being developed as part of the
[Munich Quantum Valley (MQV)](https://www.munich-quantum-valley.de) initiative.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-logo-banner-dark.svg" width="90%">
    <img src="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-logo-banner-light.svg" width="90%" alt="MQT Partner Logos">
  </picture>
</p>

Thank you to all the contributors who have helped make MQT SCPD a reality!

<p align="center">
  <a href="https://github.com/munich-quantum-toolkit/scpd/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=munich-quantum-toolkit/scpd" alt="Contributors to munich-quantum-toolkit/scpd" />
  </a>
</p>

The MQT will remain free, open-source, and permissively licensed—now and in the
future. We are firmly committed to keeping it open and actively maintained for
the quantum computing community.

To support this endeavor, please consider:

- Starring and sharing our repositories:
  <https://github.com/munich-quantum-toolkit>
- Contributing code, documentation, tests, or examples via issues and pull
  requests
- Citing the MQT in your publications (see [Cite This](#cite-this))
- Citing our research in your publications (see
  [References](https://mqt.readthedocs.io/projects/scpd/latest/references.html))
- Using the MQT in research and teaching, and sharing feedback and use cases
- Sponsoring us on GitHub: <https://github.com/sponsors/munich-quantum-toolkit>

<p align="center">
  <a href="https://github.com/sponsors/munich-quantum-toolkit">
  <img width=20% src="https://img.shields.io/badge/Sponsor-white?style=for-the-badge&logo=githubsponsors&labelColor=black&color=blue" alt="Sponsor the MQT" />
  </a>
</p>

## Getting Started

MQT SCPD is available via [PyPI](https://pypi.org/project/mqt.scpd/).

```bash
uv pip install mqt.scpd
```

> [!NOTE]
> MQT SCPD is still under development. This section will be expanded in the
> future.

The command line is the product. A chip is described by a `config.toml` and the
chip input it names; the doctor checks both, `plot` draws the chip, and `render`
writes it as GDSII or OASIS (install `mqt.scpd[klayout]` for that). The eight
benchmark chips of the paper live in
[planar-superconducting-pd](https://github.com/cda-tum/planar-superconducting-pd):

```bash
git clone --depth 1 https://github.com/cda-tum/planar-superconducting-pd.git
mqt-scpd doctor -c planar-superconducting-pd/inputs/9q/config.toml
mqt-scpd plot -c planar-superconducting-pd/inputs/9q/config.toml -o 9q.svg
mqt-scpd render -c planar-superconducting-pd/inputs/9q/config.toml -o 9q.gds
```

`plan` runs the planning steps of a chip into a run directory:

```bash
mqt-scpd plan -c planar-superconducting-pd/inputs/9q/config.toml -o runs/9q
```

The
[benchmark guide](https://mqt.readthedocs.io/projects/scpd/latest/benchmarks.html)
describes the chips and how to plan and draw them.

**Detailed documentation and examples are available at
[ReadTheDocs](https://mqt.readthedocs.io/projects/scpd).**

## Pre-1.0 Development Policy

Before version 1.0, MQT SCPD actively discourages backward compatibility across
the project, including its APIs, configuration, and saved artifacts. When a
design changes, update callers, examples, tests, and documentation to use the
current design. Avoid aliases, fallback readers, and other code kept solely to
support older versions. Regenerate artifacts from the input chip and
configuration.

Document current behavior in the user and API guides. Keep `CHANGELOG.md` and
`UPGRADING.md` in place. Start adding entries to both files with the 1.0
release. Revisit the compatibility policy at that point.

## System Requirements and Building

Building the project requires a C++ compiler with support for C++20 and CMake
3.28 or newer. For details on how to build the project, please refer to the
[documentation](https://mqt.readthedocs.io/projects/scpd). Building (and
running) is continuously tested under Linux, macOS, and Windows using the
[latest available system versions for GitHub Actions](https://github.com/actions/runner-images).
MQT SCPD is compatible with all
[officially supported Python versions](https://devguide.python.org/versions/).

## Cite This

Please cite the work that best fits your use case.

### The Munich Quantum Toolkit (the project)

When discussing the overall MQT project or its ecosystem, cite the MQT Handbook:

```bibtex
@inproceedings{mqt,
  title        = {The {{MQT}} Handbook: {{A}} Summary of Design Automation Tools and Software for Quantum Computing},
  shorttitle   = {{The MQT Handbook}},
  author       = {Wille, Robert and Berent, Lucas and Forster, Tobias and Kunasaikaran, Jagatheesan and Mato, Kevin and Peham, Tom and Quetschlich, Nils and Rovara, Damian and Sander, Aaron and Schmid, Ludwig and Schoenberger, Daniel and Stade, Yannick and Burgholzer, Lukas},
  year         = 2024,
  booktitle    = {IEEE International Conference on Quantum Software (QSW)},
  doi          = {10.1109/QSW62656.2024.00013},
  eprint       = {2405.17543},
  eprinttype   = {arxiv},
  addendum     = {A live version of this document is available at \url{https://mqt.readthedocs.io}}
}
```

### Peer-Reviewed Research

> [!NOTE]
> MQT SCPD is still under development. This section will be expanded in the
> future.

---

## Acknowledgements

The Munich Quantum Toolkit has been supported by the European Research Council
(ERC) under the European Union's Horizon 2020 research and innovation program
(grant agreement No. 101001318), the Bavarian State Ministry for Science and
Arts through the Distinguished Professorship Program, as well as the Munich
Quantum Valley, which is supported by the Bavarian state government with funds
from the Hightech Agenda Bayern Plus.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-funding-footer-dark.svg" width="90%">
    <img src="https://raw.githubusercontent.com/munich-quantum-toolkit/.github/refs/heads/main/docs/_static/mqt-funding-footer-light.svg" width="90%" alt="MQT Funding Footer">
  </picture>
</p>
