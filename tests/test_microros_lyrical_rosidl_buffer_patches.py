"""The lyrical/rolling Zephyr build compiles rosidl with -fno-exceptions and
-fno-rtti, and upstream ros2/rosidl grew code that needs both: a try/catch in
rosidl_buffer's c_helpers.cpp and dynamic_cast/typeid in as_cpu_impl().
microros_lyrical.py wraps them; these tests feed the patcher the upstream
shapes and pin the result, so a pattern that silently stops matching fails
here instead of in a firmware build.
"""
import importlib.util
import os

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@pytest.fixture()
def patcher():
    path = os.path.join(REPO_ROOT, "firmware", "zephyr", "unoq", "microros_lyrical.py")
    spec = importlib.util.spec_from_file_location("microros_lyrical", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


UPSTREAM_C_HELPERS = """\
template<typename Function>
rosidl_buffer_ret_t guarded(Function && function) noexcept
{
  try {
    return function();
  } catch (const std::bad_alloc &) {
    return ROSIDL_BUFFER_RET_BAD_ALLOC;
  } catch (...) {
    return ROSIDL_BUFFER_RET_ERROR;
  }
}
"""

UPSTREAM_AS_CPU_IMPL = """\
  template<typename A>
  static CpuBufferImpl<T, A> * as_cpu_impl(BufferImplBase<T> * impl) noexcept
  {
    if (!impl) {
      return nullptr;
    }
    if (auto * cpu = dynamic_cast<CpuBufferImpl<T, A> *>(impl)) {
      return cpu;
    }
    if (std::strcmp(typeid(*impl).name(), typeid(CpuBufferImpl<T, A>).name()) == 0) {
      return static_cast<CpuBufferImpl<T, A> *>(impl);
    }
    return nullptr;
  }
"""

UPSTREAM_TO_VECTOR_THROW = """\
    throw std::runtime_error(
            "to_cpu() for backend '" + impl_->get_backend_type() +
            "' did not return a CpuBufferImpl compatible with this Buffer's allocator.");
"""


@pytest.fixture()
def tree(tmp_path):
    """The files patch_sources() touches, in the shape upstream ships them."""
    pkg = tmp_path / "rosidl" / "rosidl_buffer"
    (pkg / "src").mkdir(parents=True)
    (pkg / "include" / "rosidl_buffer").mkdir(parents=True)
    (pkg / "package.xml").write_text("<package><name>rosidl_buffer</name></package>\n")
    (pkg / "src" / "c_helpers.cpp").write_text(UPSTREAM_C_HELPERS)
    (pkg / "include" / "rosidl_buffer" / "buffer.hpp").write_text(
        UPSTREAM_AS_CPU_IMPL + "\n" + UPSTREAM_TO_VECTOR_THROW)
    return tmp_path


def test_guarded_loses_its_try_catch_without_exceptions(patcher, tree):
    changed = patcher.patch_sources(str(tree))
    c = (tree / "rosidl" / "rosidl_buffer" / "src" / "c_helpers.cpp").read_text()
    assert "#if defined(__cpp_exceptions) || defined(__EXCEPTIONS)" in c
    assert "#else\n  return function();\n#endif" in c
    assert "rosidl rosidl_buffer c_helpers.cpp" in changed


def test_as_cpu_impl_keeps_a_cpu_check_without_rtti(patcher, tree):
    patcher.patch_sources(str(tree))
    h = (tree / "rosidl" / "rosidl_buffer" / "include" / "rosidl_buffer" / "buffer.hpp").read_text()
    # dynamic_cast/typeid stay behind the RTTI guard ...
    rtti = h.index("#if defined(__cpp_rtti)")
    assert "dynamic_cast" in h[rtti:h.index("#else", rtti)]
    # ... and a working fallback replaces them when RTTI is off, so cpu_impl_
    # is still found and to_vector() never falls through.
    fallback = h[h.index("#else", rtti):h.index("#endif", rtti)]
    assert 'get_backend_type().c_str(), "cpu"' in fallback
    assert "dynamic_cast" not in fallback and "typeid" not in fallback
    assert "#else\n  return std::vector<T, Allocator>();\n#endif" in h


def test_second_run_changes_nothing(patcher, tree):
    patcher.patch_sources(str(tree))
    assert patcher.patch_sources(str(tree)) == []
