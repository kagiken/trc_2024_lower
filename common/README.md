# educational2024_robot

<img src="https://img.shields.io/badge/-C-00599C.svg?logo=c&style=flat">
<img src="https://img.shields.io/badge/-C++-00599C.svg?logo=cplusplus&style=flat">
<img src="https://img.shields.io/badge/-Visual%20Studio%20Code-007ACC.svg?logo=visual-studio-code&style=flat">

## 使用方法
必要ファイルのコピペまたはgitsubmoduleでの利用を想定しています。
### gitsubmoduleとしての利用方法
submoduleをcmmonとして追加するには、以下のコマンドを実行します。  
```
git submodule add https://gitlab.com/kgk_doc/stm_submodules_cpp.git common
```

submodule追加後必要に応じてCMakeLists.txtを以下のように編集してください。
```
# 中略

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here（使用例）
    common/Core/Src/odrive_can.cpp
    common/Core/Src/can_comm.cpp
    common/Core/Src/dc_motor.cpp
    common/Core/Src/pid_velocity.cpp
    common/Core/Src/gpio_manager.cpp
    common/Core/Src/can_controller.cpp
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    common/Core/Inc
)
```
> **注:**  
> submoduleを含むリポジトリをcloneするには、以下のコマンドを実行する必要があります。
> ```
> git clone --recurse-submodules <url>
> ```


## プロジェクト概要
STM32マイコン向けプログラムをC言語からC++へ移行を行うと共に、ファイル構成やコーディングスタイルの統一化を目指す。

## 開発環境

 <table>
    <tr>
      <td>VScode</td>
      <td>v1.96.4</td>
    </tr>
    <tr>
      <td>STM32VSCodeExtension</td>
      <td>v2.1.1</td>
    </tr>
    <tr>
      <td>STM32CubeMX</td>
      <td>v6.13.0</td>
    </tr>
    <tr>
      <td>STM32CubeCLT</td>
      <td>v1.17.0</td>
    </tr>
 </table>

注：このプロジェクトはCubeIDEではなくVScodeの拡張機能とCubeMXを使用してCMakeで作成しています。VSCodeでのSTM開発環境構築は[こちら](https://qiita.com/Falcon496/items/79c49b4f99e5c447cc1b)を参照してください。

## 開発思想
* コーディングスタイルは[Google C++ Style Guide](https://google.github.io/styleguide/cppguide.html)に準ずる
* ハードウェア抽象化層、制御ロジック層、アクチュエータ層、アプリケーション層の各層で可能な限り分離させることで再利用性を高め、デバイス依存性を低減させる
* 各デバイスで同様な機能を持つものについては純粋仮想関数（abstract class）を定義し、実際の実装クラスはそのインタフェースを継承する形にすることでアプリケーション層のデバイス依存性を低減させる
* 上位の制御ロジックがHAL層の具体的な実装に依存しないよう、コンストラクタやセッターを通じて必要なインタフェースのインスタンスを注入する設計にする
* 可能な限り、標準C++やクロスプラットフォームなライブラリを活用する

## 構成ファイル
* 磁気エンコーダ  
Core\Inc\as5047d.hpp  
Core\Inc\multi_encoder_estimator.hpp
Core\Src\as5047d.cpp  
Core\Src\multi_encoder_estimator.cpp
* コントローラ関連  
Core\Inc\controller.hpp  
Core\Inc\can_controller.hpp  
Core\Inc\uart_controller.hpp  
Core\Inc\ros_controller.hpp  
Core\Src\can_controller.cpp  
Core\Src\uart_controller.cpp  
Core\Src\ros_controller.cpp
* モーター関連  
Core\Inc\motor.hpp  
Core\Inc\dc_motor.hpp  
Core\Inc\robomaster_motor.hpp  
Core\Inc\robomaster_motor_group.hpp  
Core\Src\dc_motor.cpp  
Core\Src\robomaster_motor.cpp  
Core\Src\robomaster_motor_group.cpp  
* インクリメンタルエンコーダ関連  
Core\Inc\incremental_encoder.hpp  
Core\Src\incremental_encoder.cpp
* 4輪オムニ速度分解  
Core\Inc\four_omni_controller.hpp  
Core\Src\four_omni_controller.cpp  
* gpio関連
Core\Inc\gpio_manager.hpp  
Core\Src\gpio_manager.cpp
* pid関連
Core\Inc\pid.hpp  
Core\Inc\pid_position.hpp  
Core\Inc\pid_velocity.hpp  
Core\Src\pid_position.cpp  
Core\Src\pid_velocity.cpp  
* オドメトリ計算関連
Core\Inc\odometry_calculator.hpp
Core\Src\odometry_calculator.cpp
* CAN通信用
Core\Inc\can_comm.hpp
Core\Src\can_comm.cpp
* ロボット状態用構造体（要改良）  
Core\Inc\robot_types.hpp  
* 各種変換コード（要改良）  
Core\Inc\math_utils.hpp  
Core\Src\math_utils.cpp  

## 各ファイル詳細
docs内に記述