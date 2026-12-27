# zmk-inertial-scroll

ZMK input processor that adds inertial (momentum) scrolling.
Real scroll events pass through; after input stops, decaying scroll events keep coming.
Cursor movement or new scroll input cancels the glide.

## 導入 (config/west.yml)
```yaml
  remotes:
    - name: tsutinoko
      url-base: https://github.com/tsutinoko
  projects:
    - name: zmk-inertial-scroll
      remote: tsutinoko
      revision: main
```

## keymap
```dts
/ {
    inertial_scroll: inertial_scroll {
        compatible = "zmk,input-processor-inertial-scroll";
        #input-processor-cells = <0>;
        // decay-percent = <92>;    // 大きいほど長く滑る
        // start-threshold = <400>; // 慣性が始まりにくいときは下げる
    };
};

&trackball_listener {
    input-processors = <&inertial_scroll>;
};
```
スクロールを生成する処理の「後ろ」に置くこと。

## ロータリーエンコーダーで使う
エンコーダーのスクロールはHIDを直接送るため、そのままでは慣性が効かない。
`inertial_wheel` behavior でトラックボールの入力デバイスにホイールイベントを流し、
`trackball_listener` の入力プロセッサ(慣性)を通す。

```dts
/ {
    inertial_wheel: inertial_wheel {
        compatible = "zmk,behavior-inertial-wheel";
        #binding-cells = <1>;
        input-device-name = "trackball@0";
    };

    inertial_scroll_rotate: inertial_scroll_rotate {
        compatible = "zmk,behavior-sensor-rotate";
        #sensor-binding-cells = <0>;
        bindings = <&inertial_wheel 1>, <&inertial_wheel 0>; // 右回り=下 / 左回り=上
    };
};

// 各レイヤーの sensor-bindings を差し替える
// sensor-bindings = <&inertial_scroll_rotate>;
```
param: 0 = 上スクロール, 1 = 下スクロール。向きが逆なら 0 と 1 を入れ替える。

## 高解像度スクロール (CONFIG_ZMK_POINTING_SMOOTH_SCROLLING=y)
1ノッチ = 16単位 になるので、`inertial_scroll` ノードに `scale = <16>;` を指定する。
実際のスクロールも慣性の出力も16倍の単位になり、慣性が1/16ノッチ刻みで滑らかに出る。

## 減衰カーブの調整
- `decay-permille` (例 980): `decay-percent` より細かい指定。0なら `decay-percent` を使う。
- `friction` (例 10): 毎tick一定量を引く。小さい慣性ほど早く止まる。0で無効。
- `tail-threshold` / `tail-decay-permille`: 遅くなってきたところだけ減衰を変える(終盤の調整)。
