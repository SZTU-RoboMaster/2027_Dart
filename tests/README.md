# 状态机主机测试

使用本机 C 编译器编译实际状态机和拆机换弹策略，无需连接 STM32。测试构建与固件构建
相互独立，不使用 ARM 交叉编译器。

```powershell
cmake -S tests -B cmake-build-goal-tests -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_BUILD_TYPE=Debug
cmake --build cmake-build-goal-tests
ctest --test-dir cmake-build-goal-tests --output-on-failure
```

测试覆盖显式选择前哨站或基地启动、`NONE` 沿用已选目标、拒绝无效目标、拒绝非待机
状态的启动命令，以及 `PREPARE` 和 `AIM` 在目标异常时进入故障恢复。
