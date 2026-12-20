# SLR CAD Models

由于原始 SolidWorks 装配体、零件及 STEP 模型体积较大（合计约 1.3 GB），未直接纳入 Git 版本历史追踪。

请前往本仓库的 **[GitHub Releases](https://github.com/LcYun53188/SLR/releases)** 页面下载对应版本的独立 CAD 压缩包：

- `SLR_Model_v*.zip` — 整机与电子元件原始 SolidWorks 模型（`Model/`）
- `SLR_Model_sim_v*.zip` — 仿真前处理模型（`Model_sim/`）
- `SLR_ModelPreURDF_v*.zip` — 用于导出 URDF/MJCF 的预处理模型（`ModelPreURDF/`）

## 本地解压目录结构

下载后请直接解压至本目录（`cad/`）下，保持如下结构即可被本地脚本（如 `software/slr_description/scripts/prepare_meshes.py`）直接识别：

```text
cad/
├── README.md
├── Model/
├── Model_sim/
└── ModelPreURDF/
```

> 注：运行 MuJoCo 仿真所需的轻量化网格文件（`.STL` / `.obj`）已直接随仓库托管在 `software/slr_description/meshes/` 中，仅运行仿真与控制代码时**无需**下载上述 CAD 压缩包。
