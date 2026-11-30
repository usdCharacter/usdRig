# GPU device

`RigExecGpuDevice` ([gpuDevice.h](../../libs/rigExec/api/gpuDevice.h)) is the
interface GPU-capable RigExec ops will run on. A host implements it on its
backend, the way it implements `RigExecTaskSystem` on its thread pool. It is
USD-free and names no graphics API. It has a CPU reference device, which
judges every backend, and a Vulkan device
([vulkanDevice.h](../../libs/rigExecGpuDevice/vulkanDevice.h)).

## Today's GPU path

A host registers the device runner with `RigExecGpuRegisterDeformRunner`
and `RigExecGpuRegisterSolveRunner`
([gpuRunner.h](../../libs/rigExecGpu/gpuRunner.h)); imaging and the Python
module do so at load. A build with `RIGEXEC_WITH_VULKAN` registers the
process's Vulkan device runner, started on its first job; a build without
it registers nothing, and every chain and solve runs on the CPU. A machine
with no Vulkan device gets the same CPU results: the runner refuses the
job and the op steps run at the boundary. Callers on any thread post work
to the runner's worker thread at a publication boundary and wait for the
result. A point chain is translated into one per-vertex program
([gpuDeformProgram.h](../../libs/rigExecMath/gpuDeformProgram.h)) whose
float CPU mirror judges the device. Points travel as interleaved x, y, z
floats. No RigExec library links OpenGL or `garch`.

`RIGEXEC_GPU_DEFORM` (`readback`, or `shader` for a consumer that draws
the program) is opt-in and changes no chain's build: every chain compiles
as with the mode off. A chain then runs on the device only when it is an op
chain cut into two or more vertex groups whose members are all Range skins
and blend shapes of sparse targets with activations fixed at Build, and no
step outside the chain reads its points. Its head runs in the graph; its
range steps wait for the publication boundary, where the device runs the
program, or the same op steps run on the CPU when no device is registered,
the device refuses the job or a member does not translate. Every other
chain runs its op steps on the CPU, bit for bit as with the mode off: a
one-group chain, a chain holding a Matrix, Wire or any other mover, a skin
whose layout can move, and a blend with dense or phased targets, live
activations or a `surfaceFrame` delta space.

## The contract

- **One owning thread.** A device belongs to the thread that created it.
  Every member but `Capabilities` runs on that thread; the reference device
  refuses calls from any other. The device runner's worker thread is that
  owner.
- **Command lists carry work across threads.** Op bodies never call a
  device. A worker records uploads, dispatches and downloads into a
  `RigExecGpuCommandList`, which is plain data, and hands it to the owning
  thread through the host's queue. No op body takes a lock for this. The
  owning thread submits the list and publishes the downloaded values once
  the fence completes.
- **Kernels by handle.** A kernel is registered once with its binding
  signature (count and read/write access per binding), its uniform block
  size, its workgroup size, and code per backend. Dispatch names the
  returned handle. The debug name only appears in errors.
- **Untyped buffers, byte-range bindings.** A buffer is bytes with a usage
  mask. A binding is a buffer, an offset and a size, and the offset is a
  multiple of `bindingOffsetAlignment`, at most 256 on every backend.
- **All or nothing.** `Submit` checks every command first. A dispatch is
  refused when its bindings or uniform size differ from the kernel's, when
  a range leaves its buffer or misses the alignment, or when two of its
  ranges overlap and either is written. A refused list runs nothing.
  Commands run in list order, and each sees the writes before it.
- **Fences.** Each submission returns a fence. Download destinations are
  written by the time it completes. A destroyed buffer's storage lives until
  every submission that names it completes. Its handle carries a generation,
  so a stale handle is refused after its slot is reused.

## Column layout

The interface knows no element type, stride or vector width, so it fixes no
layout. Today's interleaved points are the deform job's own format; the
interface does not carry them over. The store's float SoA column arenas
(step 8) bind as they lie. An arena is one buffer, and each column is a
binding at its own offset: a column of 4 KiB or more starts on 256 bytes.
A small-channel block is 256-aligned and bound once, with its columns'
offsets passed in the uniform block. Moving an output to the device is
then one upload per changed column, with no repacking.

The worked kernel shows the shape. MatrixDeform as a device kernel
([matrixDeformDevice.h](../../libs/rigExecOps/deform/matrixDeformDevice.h))
reads x, y and z from three columns and the weights from a fourth, writes
three output columns, and takes the transform in its uniform block.

## The CPU reference device

`RigExecCreateCpuReferenceGpuDevice` implements the interface in plain C++.
Buffers are 256-aligned host memory. A dispatch runs the kernel's host
function workgroup by workgroup in index order, and `Submit` completes
before it returns. It reports the strictest limits a backend may have:
256-byte binding offsets and a 128-byte uniform block, which is Vulkan's
guaranteed push-constant size.

A kernel's host code calls the shared CPU kernel, so the reference device's
answer is the CPU op's answer. `testRigExecGpuDevice` runs MatrixDeform
through the device and compares it bit for bit with the op's matrix kernel
(`ApplyMatrixKernelRange`). It covers painted, uniform and full weights,
two chained dispatches in one submission, four workgroup sizes, and a list
recorded on a worker thread and submitted by the owner. It also checks that
each malformed submission is refused before anything runs. The test links
no OpenUSD library, so CI without a GPU runs the whole path.

## The Vulkan device

`RigExecCreateVulkanGpuDevice` lives in `rigExecGpuDevice`, a static
library that links no OpenUSD library, OpenGL or `garch`. It loads the
Vulkan loader at run time (`vulkan-1.dll`, `libvulkan.so.1`), so a
machine without one gets a null device and the reason, never a load
failure. It picks a discrete GPU first, then an integrated, virtual or CPU
device (lavapipe), with one compute queue.

- **Build.** `RIGEXEC_WITH_VULKAN` defaults to ON when CMake finds the
  Vulkan headers and `glslc`, and OFF otherwise; with it OFF the device
  answers "built without Vulkan" and every other target builds as before.
  The kernels are GLSL under
  [libs/rigExecGpuDevice/shaders](../../libs/rigExecGpuDevice/shaders),
  compiled to SPIR-V by `glslc` at build time. No SPIR-V is checked in.
- **Thread.** The device keeps the reference device's rule: it belongs to
  the thread that created it. `RigExecGpuDeviceRunner`
  ([deviceRunner.h](../../libs/rigExecGpuDevice/deviceRunner.h)) owns a
  worker thread that creates a device from a factory and runs deform jobs
  (`RigExecGpuDeformJob`) and solves (`RigExecGpuSolveJob`)
  there; callers wait on
  a queue at the publication boundary. No lock is taken inside a kernel or
  a command.
- **Mapping.** A buffer is device-local memory, zeroed by the next
  submission. A submission is one command buffer with a full compute and
  transfer barrier between commands; uploads and downloads go through a
  host-visible staging buffer, and downloads are copied out when `Wait` or
  `IsComplete` sees the fence. A dispatch's uniform block is its push
  constants, followed by the invocation count as one `uint`, so the
  uniform limit is the device's push-constant size less four bytes. The
  workgroup size is specialization constant 0. An empty binding binds a
  device-owned dummy range.
- **Kernels.** The deform program kernel runs
  [gpuDeformProgram.h](../../libs/rigExecMath/gpuDeformProgram.h) from the
  same GLSL body the Storm ExtComputation compiles
  (`gpuDeformBody.glsl`, embedded into `rigExecGpu` as text at
  configure time). Its host code is the program's float CPU judge, so the
  same runner also runs on the reference device. A solve job
  (`RigExecGpuSolveJob`) keeps its particle state on the device between
  ticks and runs an ordered sequence of passes, one dispatch each: the
  XPBD constraint solve in `xpbdSolve.glsl`
  (`RigExecGpuXpbdSolveKernel`), the same passes in the same order as the
  cloth mover's CPU solve. It has no host code, so it runs on the Vulkan
  device only.
  MatrixDeform has SPIR-V too and needs `shaderFloat64` for its double
  uniform block.

### Precision

The Vulkan build of the deform body declares its accumulators `precise`,
which forbids fusing a multiply and an add. Vulkan rounds a float add,
subtract and multiply correctly, so ops made only of those agree with
their CPU code bit for bit:

| Kernel | Against | Result |
| --- | --- | --- |
| MatrixDeform | reference device (the op's SSE kernel) | bit-identical |
| Deform program: Matrix, SkinLinear, Blend, Wire | float judge | bit-identical |
| Deform program: MatrixRadial, SkinDualQuat | float judge | tolerance (sin, cos, sqrt, divide are not correctly rounded) |
| XPBD solve | `RigExecSolveCloth` | float rounding (divide, sqrt, pow) |

The removed OpenGL executor was never bit-identical to the judge either.
The float judge itself agrees with the CPU op chain to a tolerance, not to
the bit, because the op kernels compute some steps in double.
`testRigExecGpuVulkan` checks the table above on a real device, and the
runner's results on the reference device bit for bit; `testRigExecGpuDeform`
and `testRigExecGpuCloth` hold the registered runner to the CPU op chain
and the CPU cloth solve. With no Vulkan device each runs its CPU checks.

## What moves at step 11

- CUDA follows the Vulkan device. It takes PTX through
  `RigExecGpuKernelCode` and is judged against the reference device.
- Ops gain device lowering on their descriptors. An op that can run on the
  device names its kernel, and compile registers it once and records
  dispatches into the program's command lists.
- Device outputs are store columns. The USD adapter interleaves them for
  Storm as it does host columns.

## Open questions

- Where the host's queue lives. The device runner has its own; with several
  ops recording lists, one queue per evaluator or one per device decides
  how submissions from one frame are merged.
- Whether downloads stay explicit. On unified-memory devices a mapped
  buffer could replace the copy; the interface would then need a map call
  with the same fence rule.
- Uniform blocks over 128 bytes, such as skin palettes. These become
  storage bindings, not uniforms, so the limit stays Vulkan's guaranteed
  push-constant size.
- Asynchronous submission. A backend can complete fences after `Submit`
  returns. How evaluation overlaps host work with device work, and where
  it waits, is a scheduling decision that is still open.
