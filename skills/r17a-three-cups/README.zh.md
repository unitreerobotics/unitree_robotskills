# R1-7a 三杯猜球

[English](README.md) · [技能说明](SKILL.zh.md) · [安全说明](safety.zh.md)

![三杯猜球演示](../../assets/r17a-three-cups/preview.zh.webp)

把球藏好，换几次杯，再问机械臂球在哪儿。猜错了可以当场纠正，接着玩。

在玩法中，RUA 把玩家的话、桌面画面和杯子轨迹交给 GPT-6.1 Terra。Terra 判断球藏在哪只杯子里、游戏进行到哪一步，以及何时回应或指杯。它观察的间隙，本地仍在跟踪每只杯子。动图右栏根据录制时的互动记录整理。

其他 Agent 也能[独立调用这个技能](SKILL.zh.md)。模型接入和机械臂控制由调用方提供。
