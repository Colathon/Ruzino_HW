# Ruzino 框架说明（Framework3D 主场景）

本文档面向后续 `USTC_CG_26` 作业开发，目标是只看这一份文档就能快速定位 Ruzino 的核心结构与扩展入口。

---

## 1. 项目定位与整体架构

- 子仓库路径：`Framework3D/Ruzino`
- 工程名：`RUZINO_Framework3D`（CMake）
- 技术主线：`USD(OpenUSD) + Hydra + ImGui + 自定义 NodeSystem + RHI(NVRHI/GL)`

Ruzino 可理解为三层：

1. **应用层（tests/application）**：主程序入口、菜单、窗口、事件绑定。
2. **运行时层（source/Runtime）**：Stage/ECS、usdview 视口、Hydra 渲染插件、render nodes。
3. **基础层（source/Core + source/Editor + external）**：RHI、节点系统、GUI 框架、几何/材质与第三方依赖。

---

## 2. 目录地图（按职责）

### 根与构建

- `Framework3D/Ruzino/CMakeLists.txt`  
  全局选项、SDK 查找、子目录组织、输出目录定义。
- `Framework3D/Ruzino/cmake/AddLibrary.cmake`  
  封装 `RUZINO_ADD_LIB`、`UCG_ADD_APP`、`UCG_ADD_TEST`。

### 第三方与子模块

- `Framework3D/Ruzino/external/`  
  通过 `add_subdirectory` 构建的第三方（glfw/imgui/nvrhi/googletest 等）。
- `Framework3D/Ruzino/.gitmodules`  
  声明外部依赖子模块（含 `source/Core/rznode`、`source/Editor/geometry` 等）。

### 核心与编辑器

- `Framework3D/Ruzino/source/Core/`  
  `RHI`、`GPUContext`、`rznode`、仿真/求解相关基础模块。
- `Framework3D/Ruzino/source/Editor/`  
  GUI、geometry、material、python/console 等编辑器支撑模块。

### 运行时与插件

- `Framework3D/Ruzino/source/Runtime/`  
  `stage`、`usdview_widget`、`renderer`、`basic_nodes` 等运行时核心。
- `Framework3D/Ruzino/source/Plugins/`  
  可选后端/功能插件（`hd_RUZINO_GL`、`hd_RUZINO_Embree` 等）。

### 应用入口

- `Framework3D/Ruzino/tests/application/`  
  多个可执行入口；主编辑器入口是 `Ruzino.cpp`。

---

## 3. 构建系统与依赖方式

## 3.1 依赖来源

- 不是 vcpkg 主导；主要是：
  - **Git 子模块**
  - **CMake add_subdirectory**
  - **本地 SDK + find_package**

根 CMake 中关键查找项：

- `Python3` / `Python`
- `pxr`（OpenUSD）
- `OpenGL`
- `Slang`
- `AgilitySDK`（D3D12）
- `NVAPI`（Windows）
- `Embree`（可选）

## 3.2 关键开关（非常重要）

- `USTC_HOMEWORK_PLUGINS`（默认 ON）  
  作业模式：启用 `ENABLE_GL_BASED_RENDERER`/`ENABLE_EMBREE_BASED_RENDERER`。  
  同时 `source/Runtime/renderer/CMakeLists.txt` 中会跳过 `hd_RUZINO`（NVRHI 路径）与 `render_nodes` 构建块。

- `RUZINO_WITH_CUDA`、`RUZINO_WITH_TORCH`  
  控制 CUDA/Torch 相关能力。

## 3.3 输出目录

- 二进制默认输出：`Framework3D/Ruzino/Binaries/<CMAKE_BUILD_TYPE>/`

---

## 4. 主程序启动与主循环

主入口：`Framework3D/Ruzino/tests/application/Ruzino.cpp`

启动主链路：

1. 创建 `Window`（内部触发 `RHI::init(true)`，挂入 `DockingImguiRenderer`）。
2. 初始化 Python（`python::initialize()`，并加载 `GUI_py`、`stage_py`）。
3. 创建 `Stage`：
   - `argc > 1` -> `create_custom_global_stage(argv[1])`
   - 否则 -> `create_global_stage()`
4. 注册每帧逻辑：
   - before-frame: `stage->tick(...)`
   - after-frame: `UsdviewEngine::finish_render()` + `stage->finish_tick()`
5. 注册主 widget：
   - `UsdviewEngine`（Hydra 视口）
   - `UsdFileViewer`
6. 进入阻塞循环：`window->run()` -> `DeviceManager::RunMessageLoop()`

---

## 5. Stage 与场景数据模型

核心文件：

- `source/Runtime/stage/include/stage/stage.hpp`
- `source/Runtime/stage/source/stage.cpp`

`Stage` 负责：

- 持有 `pxr::UsdStageRefPtr`
- 管理时间（`current_time` / `render_time`）
- 提供创建 API（`create_sphere/create_mesh/create_distant_light/...`）
- 文件操作（`Save/SaveAs/OpenStage`）
- ECS 管理（`entt::registry` + path/entity 双向映射）
- 系统调度（`AnimationSystem`/`UsdSyncSystem`/`PhysicsSystem`/`SceneQuerySystem`）
- 监听 USD 变化（`StageListener`）

默认 stage 路径：

- `create_global_stage` 默认参数为 `../../Assets/stage.usdc`

---

## 6. 视口与渲染链路（Hydra 视角）

## 6.1 视口入口

核心文件：`source/Runtime/usdview_widget/src/usdview_widget.cpp`

- `UsdviewEngine` 使用 `pxr::UsdImagingGLEngine`
- 内部创建 `Hgi(OpenGL)`，并支持在菜单中切换 renderer plugin
- 默认/持久化相机 prim：`/FreeCamera`
- 输入管理：
  - 中键控制相机
  - 左键拾取 prim
  - Gizmo 修改 transform

## 6.2 Hydra 插件层（NVRHI 路径）

关键模块：

- `rendererPlugin.cpp`：`Hd_RUZINO_RendererPlugin` 注册
- `renderDelegate.cpp`：`Hd_RUZINO_RenderDelegate`
- `renderPass.cpp`：`Hd_RUZINO_RenderPass::_Execute`
- `renderer.cpp`：`Hd_RUZINO_Renderer::Render`

`Hd_RUZINO_Renderer::Render` 的核心行为：

1. 等待材质/纹理异步加载线程结束。
2. 上传材质数据，计算 DirtyBits（Materials/Geometry/Lights）。
3. 执行节点图：`node_system->execute(false)`。
4. 从节点图搜集 `present_color` / `present_depth`，写回 AOV render buffer。
5. 调用 `node_system->finalize()`。

这意味着渲染结果是“**Hydra 驱动 + NodeSystem 产出纹理 + AOV 展示**”的组合结构。

---

## 7. 事件系统与 UI 交互

核心文件：`source/Editor/GUI/source/window.cpp`

- `WindowEventSystem` 是字符串事件总线：
  - `subscribe(event, callback)`
  - `emit(event, string_data)`
  - `subscribe_any/emit_any` 传 `std::any`
- `Ruzino.cpp` 中常见事件：
  - `file_open_selected`
  - `file_save_as_selected`
  - `stage_reloaded`
  - `material_editor_requested`
  - `materialx_graph_changed`

常见开发方式：新增功能时先定义事件名，再在 `Ruzino.cpp` 里完成触发与订阅串接。

---

## 8. 作业开发最常用扩展点

## 8.1 新增应用入口（独立实验最推荐）

- 在 `tests/application/` 新增 `*.cpp`
- `tests/application/CMakeLists.txt` 会自动 `UCG_ADD_APP` 构建为新可执行文件

## 8.2 新增渲染节点 / 节点功能

- NVRHI 路径（非作业模式）：`source/Runtime/renderer/nodes/...`
- GL 作业路径：`source/Plugins/hd_RUZINO_GL/...`
- 通过对应 CMake 的 `add_nodes(...)` 接入系统

## 8.3 新增 Shader

- 主要位置：`source/Runtime/renderer/nodes/shaders/`
- 相关宏：`RENDERER_SHADER_DIR`、`GPU_ASSEMBLER_SHADER_DIR`

## 8.4 新增 Stage 对象

- 直接调用 `Stage` 的 `create_*` 接口，或增量操作 USD prim
- 若涉及 ECS 行为，关注 `load_prims_to_ecs()` 与 `sync_entities_to_usd()`

## 8.5 扩展 GUI 工具窗口

- 新建 `IWidget` / `IWidgetFactory`
- 通过 `Window::register_widget` 或 `register_openable_widget` 注册

---

## 9. 构建与运行（建议流程）

1. 初始化子模块  
   `git submodule update --init --recursive`
2. 准备 SDK（按课程发放内容）  
   至少保证 `SDK/OpenUSD`、`SDK/python`、`SDK/slang`、`SDK/d3d12` 可被根 CMake 找到。
3. CMake 配置  
   可带上：
   - `-DUSTC_HOMEWORK_PLUGINS=ON`（作业默认）
   - `-DCMAKE_BUILD_TYPE=Debug`（常用）
4. 构建 `Ruzino` 目标。
5. 运行 `Binaries/<配置>/Ruzino`。
6. 可指定 USD：`Ruzino <path_to_usd>`

运行时路径注意：

- 默认打开目录：`../../Assets`
- 默认 stage：`../../Assets/stage.usdc`
- MaterialX 标准库目录：相对 `libraries`（存在时自动设置环境变量）

---

## 10. 后续作业的最小阅读清单

每次开始新作业，优先重读这些文件即可：

1. `Framework3D/Ruzino/tests/application/Ruzino.cpp`
2. `Framework3D/Ruzino/source/Runtime/stage/include/stage/stage.hpp`
3. `Framework3D/Ruzino/source/Runtime/usdview_widget/src/usdview_widget.cpp`
4. `Framework3D/Ruzino/source/Runtime/renderer/source/renderer.cpp`
5. `Framework3D/Ruzino/source/Runtime/renderer/CMakeLists.txt`
6. `Framework3D/Ruzino/CMakeLists.txt`

---

## 11. 已知注意点

- `USTC_HOMEWORK_PLUGINS=ON` 时，`hd_RUZINO`（NVRHI）在 Runtime CMake 中会被跳过，功能路径与非作业模式不同。
- 默认资源路径大量依赖相对路径（`../../Assets`），工作目录不对会导致资源加载异常。
- Linux 分支的可执行路径解析代码在 `stage.cpp` 中存在可疑变量写入（如后续跨平台调试失败，优先检查此处）。

---

最后更新：2026-03-31  
适用分支：`work`
