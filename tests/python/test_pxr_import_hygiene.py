"""`import pxr` in this suite must resolve to the repo's USD install.

sys.path order is not enough to guarantee that: a meta-path finder --
an unrelated editable install's redirect hook, such as the NanoUSD one
that once hijacked this machine's interpreter -- runs before PathFinder
and can claim top-level `pxr` for another tree (there, a pure-python
shim without the API the suite needs). The shared bootstraps scrub
such finders before the first pxr import; this test pins that:

  1. in the live interpreter, no finder may claim `pxr` from outside
     the install once the bootstrap ran, and the import itself must
     land inside the install;
  2. synthetically, a hostile claim is dropped while a friendly one
     from inside the install is kept -- including through an
     unnormalized install root carrying "..", the form ctest passes.

Usage: test_pxr_import_hygiene.py [<generated schema resources dir>]
"""
import os
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import rigexec_test_env  # noqa: E402


def _usd_install():
    here = pathlib.Path(__file__).resolve().parent
    text = os.environ.get("RIGEXEC_USD_INSTALL") or str(
        here.parents[2] / "usd-install")
    return os.path.normcase(os.path.normpath(text))


def _claim_locations(spec):
    locations = getattr(spec, "submodule_search_locations", None) or []
    parts = [spec.origin or ""]
    parts.extend(str(location) for location in locations)
    return os.path.normcase("\n".join(
        os.path.normpath(part) for part in parts if part))


class _FakeFinder:
    """A minimal meta-path finder claiming top-level pxr from `origin`."""

    def __init__(self, origin):
        self._origin = origin

    def find_spec(self, fullname, path=None, target=None):
        if fullname != "pxr":
            return None
        import importlib.machinery
        return importlib.machinery.ModuleSpec(
            "pxr", loader=None, origin=self._origin)


def main():
    usd_install = _usd_install()

    # 1. The live interpreter: scrub, then nobody claims outside.
    rigexec_test_env.SetupPluginTest()
    for finder in sys.meta_path:
        find_spec = getattr(finder, "find_spec", None)
        if find_spec is None:
            continue
        try:
            spec = finder.find_spec("pxr", None)
        except Exception:  # noqa: BLE001 -- a raising finder keeps its place
            continue
        if spec is None:
            continue
        assert usd_install in _claim_locations(spec), (
            "%r claims pxr from outside %s" % (finder, usd_install))
    import pxr  # noqa: E402
    paths = list(getattr(pxr, "__path__", []))
    assert paths, "pxr imported with an empty __path__"
    first = os.path.normcase(os.path.normpath(paths[0]))
    assert first.startswith(usd_install + os.sep), (
        "pxr resolved to %s, not the install at %s" % (paths[0], usd_install))

    # 2. Synthetic: hostile dropped, friendly kept.
    hostile = _FakeFinder(os.path.join("C:", "elsewhere", "pxr", "__init__.py"))
    friendly = _FakeFinder(os.path.join(
        usd_install, "Lib", "site-packages", "pxr", "__init__.py"))
    sys.meta_path.insert(0, hostile)
    sys.meta_path.insert(0, friendly)
    rigexec_test_env.ScrubForeignPxrFinders(usd_install)
    assert hostile not in sys.meta_path, "a hostile pxr claim survived"
    assert friendly in sys.meta_path, "an install-local pxr claim was dropped"
    sys.meta_path.remove(friendly)

    # 2b. The same verdict through an unnormalized install root. ctest
    # passes USD_INSTALL_DIR verbatim from its
    # ${CMAKE_CURRENT_SOURCE_DIR}/../usd-install default, so the root
    # and the finders' origins both carry an embedded ".." above the
    # install name. Normalization must apply to both sides of the
    # comparison, or the install's own claim reads as foreign and the
    # finder carrying it -- PathFinder -- is evicted, breaking every
    # later import in the process.
    messy_install = os.path.join(
        os.path.dirname(usd_install), "usdRig", "..",
        os.path.basename(usd_install))
    messy_friendly = _FakeFinder(os.path.join(
        messy_install, "lib", "python3.11", "site-packages",
        "pxr", "__init__.py"))
    messy_hostile = _FakeFinder(os.path.join(
        "C:", "elsewhere", "pxr", "__init__.py"))
    sys.meta_path.insert(0, messy_hostile)
    sys.meta_path.insert(0, messy_friendly)
    rigexec_test_env.ScrubForeignPxrFinders(messy_install)
    assert messy_hostile not in sys.meta_path, (
        "a hostile pxr claim survived under an unnormalized root")
    assert messy_friendly in sys.meta_path, (
        "an install-local pxr claim was dropped under an unnormalized "
        "root: %s" % messy_install)
    sys.meta_path.remove(messy_friendly)

    print("RIGEXEC_PXR_HYGIENE_OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
