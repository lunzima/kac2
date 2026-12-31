# KAC2 编码器阶数常量展开性能回退报告

状态：P0 已落盘并通过位精确验收；P1 试做后无稳定收益，已回退。输出码流与解码 WAV 逐字节不变，未改预测、量化或编码决策，未引入 SIMD、线程或浮点计算。改动只在 `src/kac_internal.h` 和 `src/kac_encode.c`，未 commit，未 push。

## 1. 方法与基线

基线为改动前的工作区源码，优化前后都用同一命令构建：

```sh
make CFLAGS="-std=c99 -Wall -Wextra -pedantic-errors -Werror -O3" all
```

环境为 WSL2、GCC 16.2.0、4 vCPU。测试素材是 48 s、44.1 kHz、16-bit 双声道合成 WAV：`gen_signal()` 逐字取 `src/tests/test_roundtrip.c:29-63`，kind 0..3 各 12 s；生成器是一次性临时工具，不随仓库保留。

```sh
cc -std=c99 -O2 -Wall -Wextra gen_synth.c -o gen_synth -lm
./gen_synth synth48.wav
# synth48.wav SHA-256
# fb487233dcff9e4be320649c61d4a0aa3f08961619329a5bb323e5f607e69ac3
```

编码命令统一使用 `build/kac -S <选项> synth48.wav <输出>.kac`，选项分别为 `-V 5`、`--tier 3`、`--tier 4`、`-V 3`、`-q 0`、`--abr 128`、`--psnr 45`、`-V 8`。

## 2. 落盘改动

`src/kac_internal.h:448` `kac_step_scale`：改成按 order 的常量表达式，2/4/6/8 分别返回 `dz*2`、`dz`、`(dz*4)/6`、`dz/2`。C99 向零截断的语义不变；`dz*4` 仍在原 `int64_t` 中间量里。

`src/kac_internal.h:480` 新增 `kac_own_dot`：own tap 的 64 位乘加和按 2/4/6/8 四组常量展开；`src/kac_encode.c:1048` `kac_est_pred` 改用它，cross tap 仍加在同一个累加器、只做一次 `>> KAC_PRED_SHIFT`。

`src/kac_internal.h:533` `kac_own_adapt`：按 order 展开 live tap 后缀，每个 tap 仍走原来的 `kac_sat_w` 路径；权重饱和、方向判断和更新顺序均未改变。

## 3. P1 试验

P1 只把估计通路的 `kac_predict_ord` 改成同一个常量展开，输出逐字节相同。P0 与 P1 交替 9 轮中位：V5 3.732 s 对 3.729 s（持平），T3 4.054 s 对 4.090 s（慢 0.9%），ABR128 5.884 s 对 6.408 s（慢 8.9%）；更早的 V5 七轮结果则是 P1 慢 1.6%。收益不稳定且无正收益，按任务允许回退，最终不保留 P1。`kac_ord_step` 已共享 `kac_own_adapt`，没有额外的独立展开项。

## 4. 位精确与测试

严格 C99 构建退出码 0，零告警。`bash tests/run.sh` 为 25 passed、0 failed，包含 7 个功能测试、UBSan、ASan+UBSan、实现审计、对抗集和命令行冒烟；功能测试计数为 roundtrip 951、loop 841、bad 64、seek 235、select 73、block 178、stream 1049。

八个选项的优化前后 `.kac` 文件 SHA-256 全部一致：

```text
V5      2973132  215352fd65c4e79e3f272babfe067d1126b2a41db90e42f64b3f9332c149d50b
T3      1695996  430b3ed2be7cddb4174fb50068810e587cfd8067084c694e1436d65fe35e7f7c
T4      2260476  cc2bb24c5936a29f4a3c1739044789a13cae6cee663198480ac0a1a09f2e0278
-V3     2987804  b6b3343094f0ac54c567ea05f638e154188229e3bcb30e8fa6e882a151e43102
-q0     2971340  c2a356e0a1f23a64fee1f0066d3d2325c0d60d73afcec20de42f310543f3dd29
ABR128   770652  81ad7ee1e825b9567a3b8b3cb07cb033673845aaa94d52bad8546f89f52f607d
PSNR45  2971004  e20408877f7c400349f0c42748eb2c6a63dc483e310ac6e5eb4073d532ca17ee
-V8     2808380  a598c120d4cc5449ea442120b053c07ed0e79333910d83e2621c3b70f47a59b2
```

八个选项的解码 WAV 也逐档一致；V5 的 WAV SHA-256 为 `9c630fb411466f0573b76121ae56ab657fb0078c376c96715cdaefcc3916389d`，其余七档同样相等。

## 5. 实测结果

同一 WAV、同一选项，基线与优化二进制每轮交替运行，各 5 轮取中位；CPU 为子进程 `user+sys`。单位秒。

| 场景 | 基线墙钟 / CPU | 优化后墙钟 / CPU | 墙钟降幅 |
|---|---:|---:|---:|
| -V 5 | 4.393871 / 4.392619 | 3.642915 / 3.642043 | -17.09% |
| --tier 3 | 4.830946 / 4.825881 | 3.986243 / 3.985213 | -17.49% |
| --tier 4 | 4.296745 / 4.295912 | 3.561483 / 3.560877 | -17.11% |
| -V 3 | 4.359185 / 4.358233 | 3.614533 / 3.613535 | -17.08% |
| -q 0 | 5.250292 / 5.249196 | 4.763166 / 4.762307 | -9.28% |
| --abr 128 | 6.637154 / 6.636175 | 5.323536 / 5.322718 | -19.79% |
| --psnr 45 | 4.443075 / 4.441862 | 3.704641 / 3.703902 | -16.62% |
| -V 8 | 4.290026 / 4.289109 | 3.534029 / 3.533107 | -17.62% |

测试期间宿主机有其它负载波动，但同一场景的基线与优化值在同轮交替中取得，八个场景的降幅方向一致。

## 6. 未做项

KAC1 未改。盘点中仅 LTO 一项，实测更慢，没有可安全落地的高收益项，未强行修改。`src/v3` 未触碰，KAC2 的预测、量化、编码决策和线格式均未改。测试文件与 README 未改；仓库只新增本报告。
