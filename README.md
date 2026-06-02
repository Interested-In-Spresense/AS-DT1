# AS-DT1 ドライバ

AS-DT1 を Spresense の `Serial2` で扱う Arduino ライブラリです。

※シリアルを変更すれば、どのアーキテクチャでも実行可能です。

## Features

- ASCII / BINZ の両フォーマットに対応
- 外部トリガ / 内部トリガに対応
- 24x24（576点）データの並び替え処理を内蔵
- サンプルスケッチ付き（外部ASCII / 内部BINZ）

## Supported Boards

- Spresense (`architectures=spresense`)

    ※シリアルを変更すれば、どのアーキテクチャでも実行可能です。

## Installation

1. このフォルダを Arduino のライブラリフォルダへ配置します。
2. Arduino IDE を再起動します。
3. スケッチで `#include "ASDT1Drv.h"` を記述します。

## Quick Start

```cpp
#include "ASDT1Drv.h"

ASDT1Drv ASDT1;
static const size_t kDepthPoints = 24 * 24;
float depth[kDepthPoints];

void setup() {
	Serial.begin(115200);
	ASDT1.begin(115200, 2500);

	String resp;
	ASDT1.setFormat("ascii", resp);
	ASDT1.setExternalTrigger(resp);
}

void loop() {
	ASDT1.initCapture();
	if (ASDT1.read(depth, sizeof(depth))) {
		Serial.println(depth[0], 2);
	}
	delay(1000);
}
```

## API Reference

- `bool begin(uint32_t baud = 115200, uint32_t timeoutMs = 300)`
	Serial2 初期化とタイムアウト設定を行います。
- `void setTimeout(uint32_t timeoutMs)`
	コマンド応答待ちタイムアウトを更新します。
- `bool setBaudrate(uint32_t baud, String &response)`
	センサ/ホストの UART ボーレート変更を試みます。
- `bool setFormat(const String &format, String &response)`
	取得フォーマット（例: `ascii`, `binz`）を設定します。
- `bool getVersion(String &response)`
	`ver` コマンドを実行します。
- `bool getSensorInfo(String &response)`
	`sensorinfo` コマンドを実行します。
- `bool setExternalTrigger(String &response)`
	外部トリガモード設定コマンドを送信します。
- `bool setInternalTrigger(float fsyncHz, String &response)`
	内部トリガ周波数を設定します。
- `void initCapture(bool clearInput = true)`
	キャプチャ開始状態を初期化します。
- `bool read(float *outDepth, size_t outBytes)`
	フレームが完成していれば深度配列を返します。

## Examples

- `BasicSample.ino`
	基本的な呼び出し手順を確認できます。
- `ExternalAsciiSample.ino`
	外部トリガ + ASCII で 24x24 全点を表示します。
- `InternalBinzSample.ino`
	内部トリガ + BINZ で間引き表示します。

## Notes

- コマンドは固定 15 バイト（末尾 CR）で送信します。
- `read()` 成功時は内部バッファを消費する動作です。
- BINZ は 5 バイトから 2 点の 20-bit 値を復元します。

## License

LGPL-2.1-or-later（ソースヘッダ記載）
