# Go2-W 室内导航控制

室内自主导航的扫掠检查、受阻恢复分类和准备点入位代码，包含纯 Python 离线验证。实车启动程序与现场配置另行维护。

```bash
python -m unittest discover -s experiments/20261108_n1 -p 'test_*.py'
```

早期 L1 点到点验收通过 9/10。后期 MID-360S 阶段实测和背载机械臂 Gazebo 整链有独立验收记录。代码中的离线测试使用合成扫描与位姿，覆盖安全判断和库位入位逻辑。硬件接入需要现场地图、标定和控制互锁。

第三方依赖见 NOTICE。

历史自救自测脚本保留为 legacy_blocked_recovery_check.py。其中两个旧的分类预期与当前的保守超时策略不符。
