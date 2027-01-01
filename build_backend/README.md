# build_backend

An unmodified copy of [flit_core 4.2.0](https://github.com/pypa/flit/tree/4.2.0/flit_core) (BSD-3-Clause, see
`flit_core/LICENSE`; it contains tomli, MIT). It builds the NatuPy package and is not installed with it.

It is kept here so that `pip install` downloads nothing from PyPI and also works where PyPI is blocked,
for example in the sandbox of an AI assistant. To update it, replace the `flit_core` folder.
