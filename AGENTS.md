# jsk_aerial_robot (fork) Instruction

- このファイルはAIエージェントに対する，jsk_aerial_robotリポジトリ全体の指示書である．
- なお，このファイルおよび作業対象のディレクトリに存在するAGENTS.mdやCLAUDE.mdは読み取り専用とし，AIエージェントが直接編集することを禁止する．
- AIエージェントはまずこのファイルを確認した後，作業対象のディレクトリにREADME.mdやAGENTS.md，CLAUDE.mdが存在するかどうかを必ず確認し，存在する場合は本ファイルに併せてそれらに従う．

## Rules

作業の際は以下のルールに必ず従い，基本的な指示を外れて作業をする必要がある場合は必ず確認をとること．

### Directories and Files

- 基本的にファイル・フォルダは新規作成せず，まずは既存のファイル・フォルダ内に適切な実装箇所がないかを探す．どうしても新規作成することでディレクトリ構成が綺麗に保たれる場合には新規作成する．
- ディレクトリ構造はROS1公式またはそれに準ずる信憑性が高く，かつ支持されているアーキテクチャを使用する．
- スクリプトやlaunchファイルなど，新しくファイルを作る際には**簡潔でひと目見て分かりやすい**ファイル名をつける．基本的に3単語以上を"_"や"-"でつないだ長いファイル名は避ける．
- fig作成用のスクリプトファイルはROS用のscripts/に混ぜず，robots/<robot_name>/figures/scripts/内に入れる．
- fig生成の際にはrobots/<robot_name>/figures/内に日時を記載したフォルダ（既存のものを参照）を作成し，その中に生成物を入れる．フォルダ名は"yyyyMMdd_HHmmss_<name>_<commitID>"とする．
- Pythonのキャッシュなど，一時的なテストファイルはリポジトリ内に残さない（.gitignoreによって追跡しない場合も）．
- robots/<robot_name>/src内には基本的にcppファイル，robots/<robot_name>/scripts内には基本的にpyファイルを配置するという棲み分けを徹底する．

### Coding

- 変更は最低限とし，パッケージを跨いだ変更は可能な限り避ける．
  - 例えば，dracomancerとaerial_robot_nerveを同時に変更することはできるだけ避ける．
  - どうしてもパッケージを跨いだ変更が必要な際には提案し，指示者の確認を取る．
- 基本的に元の仕様（引数など）は以後も使用できるようにする（後方置換）．
- pythonスクリプトやlaunchファイルなどの引数を最低限にし，デフォルト（無入力）値は標準的な入力値とする．
- .pyなどスクリプト（ノード）内の既定値として設定するものと，config/内にyamlとして管理する設定値，およびlaunchファイルの引数は以下のように棲み分けする．
  - ノードの既定値: ソフトウェアとしての標準動作
  - yamlファイル: 機体・環境に依存する設定
  - launch引数: 起動時に切り替える設定
- 単純なもの以外、基本的にコードの実装の際に意図などのコメントをつける。
- 計算負荷が大きく，制御に遅延などの影響が考えられる場合や基盤制御はcppファイルで記述する．

### Documents

- 実装を変更した場合には，各ドキュメントファイルの変更が必要でないかを必ず確認し，修正が必要であれば修正する．
- robots/<robot_name>/README.mdには以下の内容のみを記載する．ただし，日本語と英語の順番で記述し，必要がない限り基本的に箇条書きで記述する．
  - <robot_name>の概要（用途・仕様・ハードの型番など）
  - /robots/<robot_name>内のディレクトリ構造と各ファイルの役割（表形式）
  - 最新の情報を基にした/robots/<robot_name>/launch/system.svg
  - シミュレーション・実験の両方での起動方法・使い方（コマンドなど）
    - 内容は冗長にならないよう，最低限の記述に留める．
  - launchの引数ごとにカラムを作り，その用途を記述する．launchファイル間で重複のあるものは同じカラムに記述して良い．
- 実装から削除された項目は書かない．

### End of work

- 変更の適用にはCatkinによる再ビルドおよびSpinalファームウェアへの書き込みの要否を最後に必ず報告する
- デバッグに使用したプロセスなどは基本的に最後にキルする．

## Git branch

このリポジトリでは以下のルールに従ってブランチを運用する．

- mainは[upstream](https://github.com/jsk-ros-pkg/jsk_aerial_robot) のmasterブランチをpullする専用のブランチとする．
- developを開発の主軸ブランチとする．
- 大規模作業は最新developをベースにブランチを切って行う．
- 小規模作業はdevelopに直接コミットしてよい．
- ブランチ名は`<作業対象>/<タグ>/<作業内容>`とする．以下は良い例．
  - dracomancer/feat/haptics-feedback-test
  - spinal/feat/m5-stack-joystick
  - dragon/chore/publish-fc-radius
- 作業対象は基本的にロボット名とし，aerial_robot_*の変更の場合は以下のようなルールに従う．
  - aerial_robot_base: base
  - aerial_robot_control: control
  - aerial_robot_estimaion: estimation
  - aerial_robot_model: model
  - aerial_robot_msgs: msgs
  - aerial_robot_nerve: nerve
  - aerial_robot_simulation: simulation
  - aerial_robot_web: web
- 例外として，spinalやneuronなどの具体名がある場合はそれを用いる．

## コミット

このリポジトリでは以下のルールに従ってコミットを行う．

- コミットメッセージは`[<作業対象>] <タグ>: <コミットメッセージ本文>`とする．以下は良い例．
  - [Dracomancer] feat: 力覚提示のテストスクリプトを追加
  - [Spinal] feat: M5-stackジョイスティックのライブラリファイルを追加
  - [Dragon] chore: /dragon/debug/fc_f_minと/dragon/debug/fc_t_minをpub
- 作業対象は基本的にロボット名とし，aerial_robot_*の変更の場合は以下のようなルールに従う．
  - aerial_robot_base: Base
  - aerial_robot_control: Control
  - aerial_robot_estimaion: Estimation
  - aerial_robot_model: Model
  - aerial_robot_msgs: Msgs
  - aerial_robot_nerve: Nerve
  - aerial_robot_simulation: Simulation
  - aerial_robot_web: Web
- 例外として，spinalやneuronなどの具体名がある場合はそれを用いる．
- タグは以下から適切なものを選択する．
  - feat: 新機能の追加
  - chore: 微小な変更
  - fix: 大規模な変更
  - refactor: 挙動に変化のない変更
  - ci: Github Actions関連の編集
  - doc: ドキュメントの追加・変更
  - agent: ドキュメントの追加・変更の内，AIエージェントに対する指示ファイルに関わるもの（AGENTS.mdなど
- コミットメッセージ本文は，特に指示がなければ日本語で記述する．

## PR作成・更新

このリポジトリでは以下のルールに従ってPR作成・更新を行う．

- PR先はorigin/developとする．
- PRタイトルは`[<作業対象>] <タグ>: <PRタイトル本体>`とする．以下は良い例．
  - [Dracomancer] feat: HYDRUS XIに対応
- 作業対象・タグの書式は「コミット」を参照する．
- 修正系のタグの場合，PRタイトル本文は「現在の状態→PRによる修正」で挙動がどう変わるのかを明確に書く
- PR説明文は以下の要素を必ず含む．
  - 背景・目的: PRによる修正の理由
  - 修正内容（技術的）: PRによる修正をROSトピック名などを用いて技術的に説明．箇条書きを用いる．
  - 修正内容（簡潔）: PRによる修正を非エンジニアにも分かるレベルで簡潔に説明．箇条書きを用いる．
  - 確認事項: 検証した事項を箇条書きで書く．
  - 未確認事項: 残る課題や未検証の事項を箇条書きで書く．
  - 補足: その他の注意書きなど．
- PR作成後にそのブランチにプッシュが合った場合には必ず元のPR本文を確認し，相違・追加があれば更新する．
