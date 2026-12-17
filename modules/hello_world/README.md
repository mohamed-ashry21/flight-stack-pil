# hello_world module

A minimal PX4 module that runs on a work queue (`INS0`) and prints a message every 5 seconds. It shows the pieces every PX4 module needs: a class derived from `px4::ScheduledWorkItem`, a `<name>_main` entry point, a `CMakeLists.txt` and a `Kconfig` entry.

| File | Purpose |
|---|---|
| `hello_world.hpp` / `hello_world.cpp` | `HelloWorld` class; `Run()` is called by the work queue |
| `hello_world_main.cpp` | Shell entry point: creates the module and schedules it every 5 s |
| `CMakeLists.txt` | Registers the module with `px4_add_module` |
| `Kconfig` | Adds the `MODULES_HELLO_WORLD` build option |

## Build and run in SITL

1. Copy this folder into PX4:
   ```bash
   cp -r hello_world ~/PX4-Autopilot/src/modules/
   ```
2. Enable it in the SITL board configuration, `~/PX4-Autopilot/boards/px4/sitl/default.px4board`, by adding:
   ```
   CONFIG_MODULES_HELLO_WORLD=y
   ```
3. Build and start the simulation:
   ```bash
   cd ~/PX4-Autopilot
   make px4_sitl gazebo-classic
   ```
4. In the `pxh>` shell, start the module:
   ```
   hello_world start
   ```
   It prints `Hello World !!!` every 5 seconds until the simulation stops.

![Module running in SITL](../../media/hello_world_sitl.png)
