# To do: check the vision attention kernel on a newer GPU

The RF-DETR vision produced wrong detections on the Jetson Orin because of one of
its Vulkan kernels. The Jetson uses other kernels now, but the suspicious code is
still active on other GPUs. Nobody has checked yet whether they are affected.

Delete this file when the check is done.

## What happened

Commit `999835592` distributes the keys of the attention among two subgroups of a
workgroup (`PARTS = 2` in `src/bitbots_vision/src/shaders/attention.comp`). On the
Jetson Orin (`VK_NV_cooperative_matrix`, driver 35.5.0) this version ran without any
error, but found only 1 of 5 balls and 6 of 18 robots. With `PARTS = 1`, all of them
were found again, and it was even slightly faster.

The cause is unknown. It might be a bug in our synchronization that also exists
elsewhere, or a problem of this old driver.

## Which GPUs have to be checked

| Kernels | Used by | Status |
| --- | --- | --- |
| `khr` | GPUs with `VK_KHR_cooperative_matrix`, e.g. recent AMD, Intel, and NVIDIA | **Not checked**, uses `PARTS = 2` |
| `cm2` | NVIDIA with `VK_NV_cooperative_matrix2` (recent drivers) | Uses another attention kernel, but falls back to the one of `khr` for small inputs |
| `nv` | Jetson with JetPack 5 | Fixed, uses `attention_panels.comp` |
| `fp16`, `fp32` | GPUs without cooperative matrices, e.g. GTX 1080 | Not affected, never uses two parts |

A recent NVIDIA GPU is sufficient for the check, because it supports both `khr` and
`cm2`. It selects `cm2` by default, so `khr` has to be requested explicitly.

## How to check

Build the package, and run the benchmark with an image of a RoboCup game. It compares
the GPU with the CPU.

```bash
pixi run -e default build --packages-select bitbots_vision
BITBOTS_VISION_KERNELS=khr pixi run -e default ros2 run bitbots_vision rfdetr_benchmark <rfdetr.gguf> <image>
BITBOTS_VISION_KERNELS=cm2 pixi run -e default ros2 run bitbots_vision rfdetr_benchmark <rfdetr.gguf> <image>
```

Look at the last line, "Largest differences to the CPU":

- **Correct:** the line logits differ by a few hundredths. We measured about 0.03 on a
  GTX 1080 and on the Jetson.
- **Broken:** they differ by much more. It was about 20 on the Jetson.

Also run the tests. The variants `khr` and `cm2` must be listed as `OK`, and not as
`SKIPPED`:

```bash
pixi run -e default build/bitbots_vision/test_rfdetr_engine --gtest_filter='*VulkanVariantTest.MatchesCpu*'
```

## If it is broken

1. Set `parts` to 1 in `VulkanEngine::attention` (`src/bitbots_vision/src/vulkan_engine.cpp`)
   and repeat the check. This fixed the detections on the Jetson.
2. To keep two parts, look at `part_barrier()` in `attention.comp` first. It only
   synchronizes a single subgroup, which might not be sufficient for matrices that are
   loaded from shared memory. This is just a guess. It can't simply be replaced by
   `barrier()`, because the subgroups take different branches.

## If it is correct

Compare the speed with one and two parts. If two parts are not faster, remove them,
because they only add complexity.
