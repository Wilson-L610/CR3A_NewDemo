# CR3A 单臂视觉闭环分拣系统 — 本地项目速查索引

本项目文档已按工程知识库与 GitHub 开源规范完成拆分，请按用途查阅对应文档：

- **仓库门面与快速启动**：[README.md](README.md)
- **工程技术总览与知识库总结**（阶段进展、技术原理、SOP 与问题复盘）：[docs/PROJECT_SUMMARY.md](docs/PROJECT_SUMMARY.md)
- **本地研发详尽手册**（代码模块 API、完整 `config/config.json` 参数、`P1–P10` 实测点位表与离线回归）：[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)

---

## 本机运行要点速览

- **环境版本**：`Python 3.13.14`，第三方依赖固化于 [requirements.txt](requirements.txt)（`pyrealsense2==2.59.2.11152`、`opencv-python==5.1.0.95`、`numpy==2.5.4`、`requests==2.34.2`），SDK 位于 `sdk/`（越疆 `TCP-IP-Python-V4` V4.6.6）。
- **生效配置**：`config/config.json`（脱敏模板见 [config/config.example.json](config/config.example.json)），标配小口径真空吸盘，`User 4 / Tool 4`，软限位 `X ∈ [-300.0, 310.0]`、`Y ∈ [-160.0, 80.0]`、`Z ∈ [-30.0, 235.0]` mm，默认速度 `50%`、`P8` 末段 `20%`。
- **本地视觉服务**：`http://127.0.0.1:8000`（`/health` 与 `/infer`，脚本内置绕过代理直连回环）。
- **核心安全红线**：改配或换吸盘后先跑 `--mode dry-run` 与 `--mode hover-p5` / `--mode hover-only`；真机运行前确认急停在手与全局速度 `>= 50%`；严禁机械臂运行期间伸手进入工作区；排查残留进程时严禁一键查杀全部 Python（避免误杀本地 8000 端口视觉服务）。

```powershell
# 离线空跑校验
python3.13 load_tray.py --count 6 --interactive-sort --mode dry-run

# 全流程交互（装盘 6 颗 + P9 拍照多轮交互分拣）
python3.13 load_tray.py --count 6 --interactive-sort --mode real

# 托盘已有料交互分拣
python3.13 pick_by_color.py --interactive --mode real

# 离线回归验收（P10 9 张对照图 100% 验准）
python3.13 test_p10_jam_vlm.py
```
