# Measuring on a machine with an NVIDIA card

You need no knowledge of this project. rustaerial simulates flying robots. We want to know how much faster a graphics card is at it than a processor. We set the limit before measuring: at least 10 times as fast as all cores of the processor. What is missing is a measurement on a desktop computer with an NVIDIA card.

## 1. Install

- The normal driver of the card. The command `nvidia-smi` must show the card.
- [Rust](https://rustup.rs) 1.99 or later, and [Python](https://www.python.org/downloads/) 3.11 to 3.14, both for 64 bit.
- [Git](https://git-scm.com/downloads).
- **Linux:** a C compiler and Python's `venv`. On Debian and Ubuntu: `sudo apt install build-essential python3-venv libvulkan1`.
- **Windows:** the "Desktop development with C++" part of the [Visual Studio Build Tools](https://visualstudio.microsoft.com/visual-cpp-build-tools/). The installer of Rust offers it. Use Windows itself, not WSL.

About 15 GB of free disk are needed, most of it for PyTorch and CUDA, and an internet connection.

## 2. Run

Close other programs, above all games, browsers and videos, plug in a laptop, and do not use the computer meanwhile. In the folder `trial-gpu` of this repository, on the branch of the trial:

```sh
python measure.py
```

On Linux it may be called `python3`. Expect it to take about half an hour, more on a slow connection. It installs nothing outside of this folder, except that Rust and pip keep what they load in their caches.

- `python measure.py --quick` shows in a few minutes whether everything works. Its numbers mean nothing.
- `--without-pytorch` leaves out the part with PyTorch and its large download.
- `--backend dx12 --out results/this-machine-dx12.json` measures with DirectX instead of Vulkan.

## 3. Send the result

At the end it prints the limits and what this machine reached. Send the file `results/this-machine.json`, also if a part failed: each part is saved as soon as it is done. It is plain text. It names the processor, the card, the driver and the system, but no user, computer or folder.

Then delete the repository. That removes everything else.

## For us: how the result is read

This was written down before anybody measured on NVIDIA:

- **Speed** is the median time of the CPU divided by the median time of the GPU, for 16,384 copies with Euler. For the CPU counts the fastest of all settings that were tried: 32 or 64 bit, all threads or half of them, the usual build or one for just this processor.
- **Accuracy** is the largest distance of all 4,096 copies after 1 s, not a typical one, in the worse of normal and wild flight and with both integrators.
- **For which models the limit of accuracy holds is open.** The design does not say it, and whoever decides has to. So the result has both readings: the two models of the trial, which are the example quadcopter and the drone with arms, and all 16 models. It names every model that misses the limit. On the Apple M2 the two met it and six others did not.
- The limit names a desktop card. One of a laptop or a data centre is reported, but does not close the decision.
