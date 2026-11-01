# 项目测试报告

测试负责人：潘舒雅（2025090906028）  
测试范围：要求 a–d、关节限位、角度转换、坐标变换、急停、异常输入、A/B 联调、资源路径、页面加载、重复执行  
测试环境：macOS，Headless Chrome 154，测试时间 2026-11-01 12:58（Asia/Shanghai）

## 自动测试结果

运行 `acceptance_test.html` 并导出结果后填写：

| 项目 | 结果 |
|---|---|
| 通过数 | 11 |
| 失败数 | 0 |
| 浏览器未捕获错误 | 0 |
| 原始结果 | `report/evidence/acceptance-results.json` |

页面冒烟测试同时通过 3/3：主示教器、分析工作台、标定工作台均加载真实 WebGL 模型，控制台错误为 0。原始结果见 `report/evidence/browser-smoke-results.json`。

## 人工验收结果

| 要求 | 结果 | 证据 | 备注 |
|---|---|---|---|
| a 示教器与标定 | 通过 | `report/evidence/A01_pendant.png`、`A02_calibration.png` | 5 轴、示教器、标定面板与 rig 自检正常 |
| b 示教编程与急停 | 通过 | `report/anim_circle.gif`、`report/evidence/acceptance-results.json` | 12 位姿闭环；急停/复位安全链自动测试通过 |
| c 轨迹分析 | 通过 | `report/evidence/C01_analysis_workbench.png`、`report/fig_trajectory.png`、`report/trajectory.json` | 图表和原始统计可追溯 |
| d 可达区域 | 通过 | `report/fig_workspace.png`、`report/workspace.json` | 图表和 60000 组采样统计可追溯 |

## 缺陷与复测

| 编号 | 复现步骤 / 错误 | 修复 | 复测结果 |
|---|---|---|---|
| D01 | 测试/演示页引用 unpkg Three.js 0.160，与项目 0.169 不一致且离线会失败 | 全部改用 `node_modules/three` 本地锁定版本 | 资源路径测试通过 |
| D02 | `test.html` 带 live-server 注入脚本，在普通静态服务下产生 WebSocket 控制台错误 | 移除注入脚本 | 页面资源扫描通过 |
| D03 | 标定页未声明 favicon，浏览器请求 `/favicon.ico` 返回 404 | 所有入口统一声明空 favicon | 三页面控制台错误为 0 |
| D04 | MOVJ/记录器对 NaN、Infinity、错误维度、负时间和非法 TCP 缺少统一拒绝 | 增加边界校验与明确错误 | 异常输入测试通过 |

## 结论

通过。自动验收 11/11、页面冒烟 3/3，浏览器控制台错误为 0；要求 a–d 的代码、页面、动画、图表和原始 JSON 均已核对。
