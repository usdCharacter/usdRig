// Copyright (c) Meta Platforms, Inc. and affiliates.
// Licensed under the terms set forth in the LICENSE.txt file available
// in plugin/usdNoodles/ in this repository.
//
// The native handle protocol of the usdNoodles bindings (fork addition).
//
// Python model objects no longer derive from the bound noodles types. A
// NodeModel holds its layout record as a bound NodeData in its ``native``
// attribute, and the live render passes hand the renderer's mirror GraphModel
// over as the ``native`` attribute of a small view-side adapter. Every binding
// that takes a NodeData or a GraphModel therefore accepts either the bound
// object itself or any Python object whose ``native`` attribute is one.
//
// The attribute must return an object its owner keeps alive (a stored
// attribute, never a temporary): the reference handed back points into it.
//
// This is a binding fragment, not a public header: include it after the
// binding's ``PXR_NAMESPACE_USING_DIRECTIVE`` and
// ``using namespace pxr_boost::python;`` lines, which it relies on.

#ifndef USDNOODLES_NATIVE_HANDLES_H
#define USDNOODLES_NATIVE_HANDLES_H

namespace {

// The bound T behind *obj*: obj itself when it is one, else obj.native when
// that is one; nullptr otherwise.
template <class T>
T* _NativeHandle(const object& obj) {
  extract<T&> direct(obj);
  if (direct.check()) {
    return &direct();
  }
  if (PyObject_HasAttrString(obj.ptr(), "native")) {
    object held = obj.attr("native");
    extract<T&> inner(held);
    if (inner.check()) {
      return &inner();
    }
  }
  return nullptr;
}

// Like _NativeHandle, but raises TypeError naming *what* when obj carries
// none, the error boost.python raised for a wrong argument type before.
template <class T>
T& _RequireNativeHandle(const object& obj, const char* what) {
  T* handle = _NativeHandle<T>(obj);
  if (handle == nullptr) {
    PyErr_Format(
        PyExc_TypeError, "expected a %s or an object whose .native is a %s", what, what);
    throw_error_already_set();
  }
  return *handle;
}

} // anonymous namespace

#endif // USDNOODLES_NATIVE_HANDLES_H
