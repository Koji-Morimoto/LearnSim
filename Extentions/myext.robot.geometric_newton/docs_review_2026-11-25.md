# ドキュメント修正依頼：`myext.robot.geometric_newton` の docs をソースに合わせる

2026-11-25

## 0. この依頼書について

### 0.1 目的

`docs/` 配下のドキュメントだけを読んで、この拡張を使うコードを書けるようにする。
そのために、ドキュメントの誤りを直し、足りない記述を足してほしい。

各項目は、ドキュメントを読んだだけで分からなかった点をソースと照合した結果である。

### 0.2 用語

| 語 | 指すもの | 指さないもの |
|---|---|---|
| ドキュメント | `docs/README.md`、`docs/index.html`、`docs/explanation_architecture.html`、`docs/howto_recipes.html`、`docs/api/*.html` | `docs/old/*.md`（旧版。直さなくてよい）、ソース内の docstring |
| リファレンス | `docs/api/` の 6 枚：`index.html`、`robot_api.html`、`collision_newton_api.html`、`view_batch_api.html`、`model_ik_command_api.html`、`layer_writer_internals.html` | レシピ集 |
| ポータル | `docs/index.html` | `docs/api/index.html`（これはリファレンス）、`docs/README.md` |
| 解説 | `docs/explanation_architecture.html` | |
| レシピ | `docs/howto_recipes.html` の各レシピ（今はレシピ 1〜10。U-01 でレシピ 11 を足す） | `demo/*.py`（デモ。ドキュメントではない） |
| ソース | `myext/robot/geometric_newton/` 配下の `.py` | テスト、デモ |

### 0.3 項目の分類

| 分類 | 意味 | 何をするか |
|---|---|---|
| **誤り** | ドキュメントに書いてあるが、ソースの動作と違う | ドキュメントをソースに合わせて書き直す |
| **欠落** | ソースにはある機能・決まりが、ドキュメントに書かれていない | ドキュメントに書き足す |
| **要判断** | ドキュメントとソースが違い、どちらが意図どおりか決まらない | 0.4 の「要判断の決め方」に従って決め、ソースかドキュメントの一方を直す。決めた結果と理由を報告する |
| **未確定** | ソースを読んでも挙動が決まらない（実行環境に依存する、など） | 実機で確かめてからドキュメントに書く。確かめた結果、ソースを直すかどうかの判断が要るものは、続けて「要判断」として扱う（U-02） |

1 つの項目に「誤り」と「欠落」の両方が書いてあるもの（例：E-07）は、間違った記述を直し、足りない記述も足す。

### 0.4 進め方の決まり

- **ソースを正とする。** 分類が「誤り」「欠落」の項目では、ソースは変えずにドキュメントを直す。ソースを変えてよいのは「要判断」で、ソースを直すと決めた場合だけ。
- **直す場所**：各項目の「直し方」「場所」「書き足す場所」の欄に書いたページを直す。そのうえで、ドキュメントの全ページ（0.2 の「ドキュメント」）を検索する。同じ誤りがほかのページにもあれば、それも直す（「欠落」の項目は、指定したページに足せばよい。ほかのページにまで足す必要はない）。すでに正しく書いてあるページは変えない。たとえば R-01 では、リファレンスに足りない記述を `api/robot_api.html` に足す。正しく書いてあるレシピ 2・7・8 は変えない。
- **要判断の決め方**：実装担当が決めてよい。依頼者に聞く必要はない。決める基準は次のとおり。
  - 次の 2 つを両方満たすなら、**ソースを直す**（ドキュメントに書かれている挙動のほうに合わせる）。どちらかを満たさなければ、**ドキュメントを直す**（現状のソースに合わせる）。
    1. 変更するソースファイルが 1 つだけで、かつ、そのファイルの変更が 50 行以下（2 ファイル以上にまたがる変更は、行数にかかわらずこの条件を満たさない）。行数は、ソースファイル（`myext/robot/geometric_newton/` 配下）の追加行と削除行の合計で数える。テストの追加は数えない。
    2. 変更後に `run_tests.ps1` の全テストが通る。
  - 例：E-14 を「公開する」形で直すには、`model/__init__.py` の 1 ファイルに import と `__all__` の 2 行を足せば足りる（トップの `__init__.py` は `model` の `__all__` をそのまま取り込むため変えなくてよい）。よって条件 1 を満たす。
  - ソースを直したら、`powershell -ExecutionPolicy Bypass -File run_tests.ps1` を実行し、全テストが通ることを確かめる。通らなければソースの変更を戻し、ドキュメントを直す側にする。
- **実機**：この依頼書で「実機」とは、Isaac Sim 6.2.0 を新しく起動して動かすこと（例：`C:/isaacsim-6.2.0/tools/myext/run_sim.bat <スクリプト>`）。依頼者がすでに開いている Isaac Sim の画面は使わない。
- **検証用のファイル**：実機確認（4 節）やソースの修正のために、スクリプトやテストを作ってよい。置き場所は `docs/` の外（例：拡張ルートの `review_checks/`）にする。
- 行番号は 2026-11-25 時点のもの。ずれていたら関数名で探す。
- `docs/old/` は直さない。
- **報告**：作業が終わったら、依頼者（この依頼書を渡した人）に、チャットの返答として表で報告する。列は「項目 ID｜対応（直した／直さなかった）｜直したファイル｜理由・決めた内容」。「直したファイル」には、直したドキュメントのページと、要判断でソースを直した場合はそのソースのファイルも書く。項目は R-01〜R-09、E-01〜E-24、M-01〜M-16、U-01〜U-02 の全部。要判断（E-02、E-14、U-02）は決めた内容と理由を書く。未確定（U-01、U-02）は実機で確かめた結果も書く。

---

## 1. リファレンスとレシピの食い違い（判定済み）

ドキュメントの中で、リファレンスとレシピの書き方が違っていた項目。どちらが正しいかをソースで判定した。

| ID | 項目 | 正しい側 | 分類 | ソースの事実 | 直し方 |
|---|---|---|---|---|---|
| R-01 | `robot.links[...]` / `robot.joints[...]` | レシピ | 欠落 | `robot.py:385-386` で `self.joints = {名前: GeometricJoint}`、`self.links = {名前: GeometricLink}` を生成している。再構築のたびに作り直される | `api/robot_api.html` のプロパティ表に `links: dict[str, GeometricLink]`、`joints: dict[str, GeometricJoint]` を足す。キーはリンク名・関節名 |
| R-02 | `collider_paths` の型 | レシピ | 誤り | `robot.py:1417` は `dict[str, list[str]]`（リンク名 → コライダー prim パスの一覧） | `api/robot_api.html` の `tuple[str, ...]` を直す |
| R-03 | `add_structure_listener` のコールバック引数 | レシピ | 誤り | `robot.py:77` で `StructureListener = Callable[[list[str], list[str]], None]`。引数は（再構築前の DOF 名一覧, 再構築後の DOF 名一覧）。呼ばれるのは `_rebuild` の最後（`robot.py:1213-1215`） | `api/robot_api.html` の `Callable[[GeometricRobot], None]` を直し、引数の意味と呼ばれる時点を書く |
| R-04 | `model.attach()` の引数 | レシピ | 誤り | `model/spec.py:515` は `attach(other, parent_link, mount_transform=None, *, name, base_name=None)`。`name` は**必須**のキーワード引数で、`other` の全リンク・全関節の名前の前に `f"{name}/"` が付く。結合に使う固定関節の名前は `f"{name}/mount"`。`components` には親側（`base_name` か `self.name`）と子側（`name`）が登録される（`spec.py:545-549`） | `api/model_ik_command_api.html` の `attach(child, parent_link, origin=None, *, joint_name=None)` を直す。例として「`cart.attach(arm, "body", name="left")` なら、アームの `joint1` は `left/joint1` になり、`robot.get_component("left")` で取り出せる」と書く |
| R-05 | `transforms.translation()` の引数 | レシピ | 誤り | `model/transforms.py:71` は `translation(x=0.0, y=0.0, z=0.0)`。`make_transform` も引数名は `(rotation=None, position=None)`（`transforms.py:44`）。import はどちらの書き方でも使える（`__init__.py` が `model` の `transforms` を再公開している） | `api/layer_writer_internals.html` の関数表の `translation(xyz)`、`make_transform(rotation, translation)` を直す |
| R-06 | `from_dh` 等に `base_transform` を渡せるか | レシピ | 欠落 | `from_dh` / `from_mdh` / `from_screw` / `from_urdf` は `from_model` を呼ぶ（`robot.py:444-462`）。そのため `style` と `base_transform` を受け付け、残りの kwargs が `__init__` へ渡る | `api/robot_api.html` の「`**kwargs` は `__init__` へ転送」を、「`from_model` へ転送（`style`・`base_transform` も可）」に直す |
| R-07 | PhysX バックエンドを使う前提 | 解説ページ | 誤り | `collision.py:327-346` の `_prepare()` が判定の前に `robot.flush_to_usd()` を自動で呼ぶ。`write_target="fabric"` のままでよい。`collision_mode="static"`（既定）なら Stop 中でも Play 中でも使える。`"kinematic"` だと Stop 中は `RuntimeError` になる | `api/collision_newton_api.html` の警告「`write_target="usd"` かつ Play=ON が必要」を、上の条件に直す |
| R-08 | 直動関節と距離の単位 | 「ステージ長さ単位」と書いた側 | 誤り | ソースは `metersPerUnit` を一度も読まない（`grep` で 0 件）。直動関節の値、`clearance`、`max_distance`、`separation`、位置はすべてステージ単位のまま扱われる。`builder.py:44` の docstring も「ステージの単位系」としている | ドキュメントの全ページで、長さの単位として m と書いてある箇所を全部直す。表記は問わない（`[m]`、`m`、`メートル`、`[m/s]` など）。直す文言は「ステージの長さ単位（`metersPerUnit=1` のとき m）」。速度なら「ステージの長さ単位/s」とする。ただし、URDF ファイルそのものの単位（URDF の仕様では m）を説明している文は直さない。その場合は「URDF の値は換算せずステージの長さ単位としてそのまま使う」と書き添える。誤りを書いているのは `api/robot_api.html`（例：「直動関節は常にメートル m」）と `api/model_ik_command_api.html`。正しく書いているのは `api/index.html` と `explanation_architecture.html`。R-08 は U-02 より先に、いまのソースの挙動どおりに直す。U-02 の結果で文言を変える場合は、U-02 の行の指示に従う |
| R-09 | IsaacRobotAPI からのコンポーネント名の決まり方 | （どちらにも書かれていない） | 欠落 | `usd_reader.py:284-285` に決まりがある。コンポーネント名は `isaac:namespace` 属性（空でなければ）か、prim 名。同じ名前が重なったら、ルートからの相対パスで区別する。どのリンクが属するかは、`isaac:physics:robotLinks` で明示されていればそちら、なければいちばん深い祖先の IsaacRobotAPI prim | `api/robot_api.html` の「自動生成の優先順位」に名前の決まりを足す。ここで「ルート」とは、`from_articulation` に渡したロボットのルート prim のこと（`usd_reader.py:352-379`）。例を 2 つ付ける。例 1：`/World/Robot/arm0`（namespace なし）→ `"arm0"`。例 2：`/World/Robot/arm0/gripper` と `/World/Robot/arm1/gripper` がどちらも `gripper` なら、`"arm0/gripper"` と `"arm1/gripper"`。これ以外の場合（namespace どうしの重なりなど）の細部は、`usd_reader.py:352-379` の処理をそのまま文章にする |

---

## 2. リファレンスの誤り（ソースとの照合で新たに見つかったもの）

| ID | 場所 | ドキュメントの記述 | ソースの事実 | 分類 |
|---|---|---|---|---|
| E-01 | `api/robot_api.html` `check_collisions` の `scope` | 既定は `"all"` | `robot.py:1592-1596`：`from_articulation` で既存の USD から作ったロボットで、その USD に `physxArticulation:enabledSelfCollisions=false` とあれば `"environment"`。それ以外（DH などのパラメータから作ったロボットを含む）は `"all"`。`compute_clearances` も同じ（`newton_backend.py:1489`） | 誤り |
| E-02 | `api/robot_api.html` `fk_backend` | `"auto"` は単体 32 DOF 未満で numpy、32 以上で newton | 単体ロボットの `_compute_world`（`robot.py:1819-1823`）は `"newton"` のときだけ Newton を使う。`"auto"` は常に NumPy。`_AUTO_FK_MIN_DOFS = 32`（`newton_backend.py:63`）はどこからも使われていない。View だけ「16 台以上かつ CUDA あり」で Newton になる（`robot_view.py:237-243`） | **要判断**：32 DOF で切り替える処理を作るか、ドキュメントを直すか。ドキュメントを直す場合の対象は、`api/robot_api.html` の `fk_backend` 引数の説明、`api/index.html` の設定キー表の `fk_backend` の行、`api/index.html` の「型エイリアス・しきい値定数一覧」表の `_AUTO_FK_MIN_DOFS`。ソースを直す場合は、単体ロボットの `"auto"` を「DOF 数が `_AUTO_FK_MIN_DOFS`（32）以上かつ CUDA ありなら Newton、それ以外は NumPy」にする（View の判定 `robot_view.py:237-243` と同じ形）。そのうえで `api/robot_api.html` の `fk_backend` の説明と `api/index.html` の設定キー表の `fk_backend` の行に、「かつ CUDA あり」と View の条件（16 台以上かつ CUDA あり）を書き足す。`api/index.html` の定数表の `_AUTO_FK_MIN_DOFS` は、使われるようになるので残す。ドキュメントを直す場合は、`"auto"` の説明を「単体ロボットでは常に NumPy。View だけ、16 台以上かつ CUDA ありで Newton」とし、定数表から `_AUTO_FK_MIN_DOFS` を消す |
| E-03 | `api/robot_api.html` `get_jacobian_matrices` | `mimic_matrix` 合成済み | `robot.py:900-905`：mimic の従動軸の列は「その軸だけを動かした値」で、合成されていない。合成済みが欲しいときは `model.jacobian(q, reduced=True)` | 誤り |
| E-04 | `api/robot_api.html` `GeometricRobotComponent.independent_dof_indices` | 親 robot 内の独立 DOF インデックス列 | `robot.py:2102-2106`：コンポーネント内のローカル番号（`0..num_dofs-1`）。`dof_indices` のほうは親 robot 内の番号（これはドキュメントどおり） | 誤り |
| E-05 | `api/robot_api.html` `get_variants` / `get_variant_choices` | `dict[tuple[str, str], str]` / `dict[tuple[str, str], tuple[str, ...]]` | `robot.py:1010-1026`：`{prim パス: {VariantSet 名: 選択}}` / `{prim パス: {VariantSet 名: [候補, ...]}}` の入れ子辞書。`component.get_variants()` も同じ形 | 誤り |
| E-06 | `api/robot_api.html` `refresh_colliders` / `reload_colliders` / `collider_layers` | `-> bool` / `-> None` / `tuple[tuple[str, bool], ...]` | `robot.py:1435-1451`：`refresh_colliders()` は `None` を返し、キャッシュを捨てて再構築の印を付けるだけ。`reload_colliders()` は、捨てたうえで読み直した `dict[str, list[str]]` を返す。`collider_layers` は識別子の `list[str]` | 誤り |
| E-07 | `api/robot_api.html` `detach_collider_layer` / `attach_collider_layer` | 戻り値 `None` / 「登録識別子」 | `robot.py:1542-1574`：`detach` は 1 つ以上外せたら `True` を返す `bool`。引数が `None` なら取り付けた全部を外す。`attach` の戻り値は `Sdf.Layer.identifier`。`set_collider_layer_enabled` / `detach` にそのまま渡せる | 誤り＋欠落（0.3 の最後の段落） |
| E-08 | `api/robot_api.html` `active_command_converters` | `dict[str, GeometricCommandConverter]` | `robot.py:1238`：有効な変換の名前の `list[str]` | 誤り |
| E-09 | `api/robot_api.html` `get_world_poses` | `(1, 3)` / `(1, 4)` | `robot.py:834-837`：`(3,)` と `(4,)`（w, x, y, z） | 誤り |
| E-10 | `api/robot_api.html` `get_dof_indices` / `get_joint_indices` / `get_link_indices` | `list[int]` | `robot.py:559-572`：3 つとも `np.ndarray`（int） | 誤り（実害は小さい） |
| E-11 | `api/robot_api.html` `draw_colliders` | `-> None` | `robot.py:1361-1369`：`int`（描いた数）を返す。`pairs=None` のときは直前の `check_collisions` / `compute_clearances` の結果を使う（「全コライダーを通常色」ではない） | 誤り |
| E-12 | `api/model_ik_command_api.html` `adjacent_link_pairs` | `(max_hops=1) -> set[tuple[str, str]]` | `model/spec.py:330`：引数なし。`list[tuple[親リンク, 子リンク, 関節名]]` を返す | 誤り |
| E-13 | `api/model_ik_command_api.html` `with_prefix` | `(prefix, *, component=None)` | `spec.py:498`：`(prefix)` だけ。コンポーネントのリンク名にも接頭辞が付く | 誤り |
| E-14 | `api/model_ik_command_api.html` `serial_model` | `serial_model(name, link_names, joints)`、トップから使える前提で書かれている | `spec.py:589`：`serial_model(name, joint_specs, link_names)`（引数の順が逆）。`model/__init__.py` からもトップの `__init__.py` からも公開されていない。使うには `from myext.robot.geometric_newton.model.spec import serial_model` | **要判断**：公開するか、ドキュメントから消すか。公開する場合も、ドキュメントの引数の順は `(name, joint_specs, link_names)` に直す。公開しない場合は、ドキュメントから消さずに「トップからは公開していない。使うときは `from myext.robot.geometric_newton.model.spec import serial_model`」と書く |
| E-15 | `api/model_ik_command_api.html` `to_urdf` / `is_kinematically_equal` | `to_urdf(robot_name=None)` / `(other, *, atol=1e-9)` | `spec.py:578`：`to_urdf(path=None, *, robot_name=None)`（`path` を渡すとファイルにも保存）。`spec.py:560`：`is_kinematically_equal(other, tol=1e-9)`（引数名は `tol`、キーワード専用ではない） | 誤り |
| E-16 | `api/model_ik_command_api.html` の関節 Spec | `parent_frame` / `child_frame` に既定値が書かれていない | `spec.py:60-61`：既定値は単位行列（`field(default_factory=tf.identity)`）。`axis` は関節座標系で表した向き（`spec.py:11`） | 欠落 |
| E-17 | `api/collision_newton_api.html` `GeometricCollisionFilter.from_model` | `(model, *, adjacent=True, adjacent_hops=1, extra_pairs=())` | `model/collision_filter.py:52`：`from_model(model)` だけ。`merged_with(other, *, prefix="", other_prefix="")`（`:66`）には接頭辞の引数がある | 誤り |
| E-18 | `api/collision_newton_api.html` `GeometricLinkSet` / `find_colliders` | `GeometricLinkSet(stage, link_prim_paths, *, component_of_link=None, robot_name="")`、`find_colliders(stage, root_prim_path)` | `collision.py:136`：`GeometricLinkSet(robot, link_names, name)`。`collision.py:95`：`find_colliders(stage, link_prim_path, other_link_paths=())`。`union(other, name=None)`（`:153`）。`collider_paths` は `dict[str, list[str]]` | 誤り |
| E-19 | `api/collision_newton_api.html` `GeometricCollisionChecker` / `GeometricContactMonitor` | 生成方法が書かれていない | `collision.py:203`：`GeometricCollisionChecker(stage)`。`collision.py:430`：`GeometricContactMonitor(robots, max_events=10000)`（`robots` は 1 台でもリストでもよい） | 欠落 |
| E-20 | `api/view_batch_api.html` の取得系メソッド | `(K, M) float64` の NumPy 配列 | `robot_view.py:428-483`：`get_dof_positions` / `get_dof_limits` / `get_world_poses` / `get_link_world_poses` は **`wp.array`（float32、device="cpu"）** を返す。`get_dof_indices` / `get_joint_indices` / `get_link_indices` は `wp.array`（int32）。`get_link_world_matrices` だけが NumPy の float64 | 誤り |
| E-21 | `api/view_batch_api.html` `environment_roots` | 各環境に対応する障害物ルート（長さ N か、共通 1 パス） | `newton_backend.py:1957-1962`：全ロボット共通の障害物（Newton の `world=-1`）としてまとめて登録する。ロボットごとの環境ではない。`None` なら `/World`（なければ `/`）を自動で探す | 誤り |
| E-22 | `api/collision_newton_api.html` `BatchedNewtonScene` | 表にメソッドが並び、コンストラクタ引数の意味が書かれていない | `newton_backend.py:1856-1866`：`environment_roots` は E-21 と同じ意味。`bake_adjacent_filter=True` は隣り合うリンクの組を、ブロードフェーズの段階で除外する。`base_batch` は `(N, 4, 4)` | 欠落 |
| E-23 | `api/model_ik_command_api.html` `UsdArticulationSource.components` | 例 `{"arm": "/World/Bot/arm*"}`（パターンの記法の説明なし） | `usd_reader.py:224-229`：「その prim 自身」「その配下」「`fnmatch` のワイルドカード一致」のいずれかで照合する | 欠落 |
| E-24 | `api/robot_api.html` `set_command_converter(when=...)` | キーは `(prim_or_pattern, variant_set)` | `robot.py:1228-1230` と `:1028-1032`：prim はパターンではなく、ロボット prim からの相対パスか絶対パス。空文字 `""` はロボットのルート prim（`root_prim_paths[0]`）。全部の条件が一致したときだけ有効になる | 誤り |

---

## 3. ドキュメントに書き足すこと（ソースで挙動が決まっているもの）

全部「欠落」。各項目の「書く内容」は、ソースから読み取った事実。これを該当するページに書き足す。

| ID | 書き足す場所 | 書く内容（ソースの事実） |
|---|---|---|
| M-01 | `api/index.html`（新しい節「import できる名前」） | トップの `myext.robot.geometric_newton` から import できるのは `__init__.py` の `__all__` に挙がっているもの。`model` の全公開名（`transforms`、`DHRow`、`IKSolver`、`register_ik_solver`、`LinearCommandConverter` など）と、`_LAZY` の名前（`GeometricRobot`、`GeometricScene`、`GeometricLayer`、`GeometricVisualStyle` など）。`_LAZY` の名前は初めて参照したときに import されるので、Kit なしの Python でも `model` 側の名前は使える。Kit なしで使う場合は、拡張のルート（`myext/` を含むフォルダ）を `sys.path` に足す（`tests_pure/helpers.py:11-12` と同じ方法）。一覧表を載せる |
| M-02 | `api/model_ik_command_api.html` の DH / MDH / Screw 節 | （1）名前の決まり（`model/sources.py:18`）：リンクは `link0`（根）〜`link{n}` と `tool`。関節は行の `name`（省略時は `joint1`〜）と、末尾の固定関節 `tool_fixed`。（2）`DHRow` / `MDHRow`：回転関節なら `theta` に、直動関節なら `d` に、関節値 `q` が足される。`theta` は `q=0` のときのオフセット。（3）`base` / `tool` / `tool_home` は 4×4 行列（`None` なら単位行列）。（4）`ScrewAxisRow`：`direction` は単位ベクトル（自動で正規化される）。回転関節の `moment` は `point × direction`。直動関節では `moment` を使わない。`ScrewAxisRow.through(point, direction, ...)` で、軸上の 1 点と向きから作れる（`sources.py:191-240`）。軸は `q=0` のときの根リンク座標系で与える |
| M-03 | `api/model_ik_command_api.html` の URDF・表示スタイル節 | `UrdfSource(urdf_path, name=None)`（`sources.py:275`）。読むのは運動学だけで、メッシュは読まない。形状は簡易カプセル（`robot.py:459-460`）。`GeometricVisualStyle` のフィールド（`builder.py:43-53`）：`link_radius`、`joint_radius`、`joint_length`、`link_color`、`revolute_color`、`prismatic_color`、`collisions`、`collision_radius`。寸法はステージの単位 |
| M-04 | `api/model_ik_command_api.html` の IK 節 | （1）`KinematicChain` のフィールド（`model/chain.py:69-80`）：`variable_names`（最適化変数＝独立 DOF の名前）、`dof_indices`（各変数に対応するロボットの DOF 番号）、`lower_limits` / `upper_limits` など。（2）`apply=False` で受け取った `IKResult.dof_positions` は、`robot.set_dof_positions(res.dof_positions, dof_indices=solver.chain.dof_indices, unit="rad")` で反映する。（3）`IKResult.dof_positions` は、`angle_unit` が何であっても常に rad（`robot.py:973`）。（4）`target_orientation` は (w, x, y, z) の四元数か 3×3 回転行列（`model/ik.py:148-155`）。（5）`apply=True` でも、反映されるのは `success=True` のときだけ（`robot.py:983`）。（6）自作のソルバーは `IKSolver` を継承して `solve(target_position, target_orientation=None, *, seed=None) -> IKResult` を実装する。コンストラクタは `(chain, config=None)`。`self.chain` と `self.config` が使える。`solve` に渡る目標は `chain.base_link` 座標系（`ik.py:102-185`）。（7）`set_active_dofs` に渡す名前は `chain.variable_names` の中のもの |
| M-05 | `api/model_ik_command_api.html` の指令変換節 | （1）自作の変換器の `to_dof_positions(command)` は、`input_names` の順に並んだ `np.ndarray`（形状 `(..., 入力数)`）を受け取り、`(..., 出力数)` を返す。逆変換できないときは `from_dof_positions` で `NotImplementedError` を投げる（`model/command.py:47-50`）。（2）`InterpCommandConverter`：`table_inputs` は 2 個以上で単調増加、`table_outputs` は形状 `(K, 出力数)`。範囲の外は両端の値に切り詰める。`output_for_inverse` は逆変換に使う出力 DOF 名で、その列は単調でなければならない（`command.py:87-128`）。（3）`LinearCommandConverter` が逆変換できるのは、`matrix` の階数が入力数に等しいときだけ。（4）`apply_command` の辞書（`robot.py:1263-1292`）：ある変換の入力が全部そろっていればその変換を使う。残ったキーは DOF 名として、`unit` の単位でそのまま設定する。どちらでもないキーは `KeyError`。同じ DOF に 2 か所から書こうとすると `ValueError` |
| M-06 | `api/collision_newton_api.html` `GeometricCollisionPair` の節 | （1）結果は、リンクの組（環境物との判定なら「リンクと環境コライダーの prim」の組）ごとに 1 件。接触点がいくつあっても、`separation` がいちばん小さい（最も深い）1 点を入れる（`newton_backend.py:1342-1345`）。（2）within の組では `link_a < link_b`（文字列順）にそろえる。点と法線もそれに合わせて入れ替える。（3）`normal` の向きは A→B（Newton の shape0→shape1 の定義どおり）。（4）`check_collisions` の結果のリストは、`(kind, link_a, link_b（None なら path_b）)` を並べ替えのキーにした昇順。`compute_clearances` の結果は、`separation` の昇順（負＝めり込みが先頭）。（5）`separation <= clearance` の組を返す |
| M-07 | `api/robot_api.html` と `api/collision_newton_api.html` の `scope` の説明 | （0）`"all"` は `"within"` と `"environment"` の両方（`newton_backend.py:1493-1499`）。（1）`robot.check_collisions` で、`"within"` はそのロボットの全リンク同士。kind は同じコンポーネントなら `within_component`、違えば `between_components`。（2）`"environment"` は、そのロボット以外の全コライダー。**共有シーンに登録された別のロボットのリンクも、ここに kind=`"environment"`（`link_b=None`、`path_b`＝相手のコライダー prim）として入る**（`newton_backend.py:1380-1415`）。kind が `between_robots` になるのは `scene.check_between` を使ったときだけ。（3）`component.check_collisions("within")` はそのコンポーネントのリンク同士だけを見る。`"environment"` はロボット全体の外側を見る。そのため、コンポーネント同士の干渉は出ない（`robot.py:2225-2235`）。（4）`GeometricRobotView.check_collisions_batch` は、ロボット同士の干渉を判定しない。各ロボットについて、自分のリンク同士と共通の障害物だけを見る（`newton_backend.py:1837-1852`、`:2232-2233`） |
| M-08 | `api/collision_newton_api.html` `GeometricScene` の節 | （1）環境物の登録には 2 つのモードがある。`add_environment()` を 1 回も呼んでいなければ、自動検出モード（`/World`（なければ `/`）の下にある、有効な `CollisionAPI` 付きの Gprim のうち、登録したロボットに属さないもの）。1 回でも呼ぶと明示登録モードになり、渡したルートの下だけを見る（`newton_backend.py:658-682`、`:895-902`）。`clear_environment()` で自動検出モードに戻る。（2）`robot.check_collisions` / `compute_clearances` は、scope に環境が含まれるとき毎回 `sync_environment(reset_manual_overrides=False)` を呼ぶ（`:1208-1210`）。そのため、USD で動かした障害物は自動で反映される。（3）`set_obstacle_pose` で置いた姿勢は、その障害物に「手動で置いた」印を付けて残す。自動の同期では上書きされない。`sync_environment()`（既定 `reset_manual_overrides=True`）を明示的に呼ぶと、USD / Fabric の姿勢に戻る（`:1125-1137`）。（4）登録されていないパスを `set_obstacle_pose` に渡すと `KeyError`。（5）`add_model(model, link_prim_paths, *, name=None, collision_filter=None, base_matrix=None)` は代理オブジェクトを返す（`:626-645`）。（6）`close()` の後で使うと `RuntimeError`（`:960-962`） |
| M-09 | `api/robot_api.html` `collision_filter` の節 | （1）`robot.collision_filter` はロボットが持つフィルタそのものを返す。`add_pair` などで変えた内容は、次の判定からすぐ効く。判定のたびにフィルタを参照するため（`newton_backend.py:1323`）。ただし、`BatchedNewtonScene` を `bake_adjacent_filter=True` で作った場合、焼き込まれるのは隣り合うリンクの組だけ。（2）`add_pattern` の記法は `fnmatch.fnmatchcase`（大文字小文字を区別するワイルドカード）で、組の順番は問わない（`collision_filter.py:8`、`:94-95`）。（3）再構築のときは自動で入れた除外（隣接リンクなど）だけを作り直し、利用者が足した除外は残す（`robot.py:363-372`） |
| M-10 | `api/robot_api.html` `touching_pairs` / `ignore_touching_pairs` | （1）`touching_pairs()` は、`collision_filter` を空にしたうえで、ロボット内でいま重なっている組を全部返す。診断用（`robot.py:1625-1633`、`newton_backend.py:1461-1463`）。（2）`ignore_touching_pairs(reason=None, *, samples=0, ...)` は、見つけた組を `collision_filter` に足し、足した `(link_a, link_b)` の一覧を返す。`samples=0` なら、いまの 1 姿勢で重なっている組を全部足す。理由ラベルの既定は `"touching_at_setup"`。`samples>0` なら、ランダムな姿勢で `always_ratio` 以上の割合で重なった組だけを足す。既定のラベルは `"always_touching"`。取り消しは `collision_filter.remove_by_reason(reason)`（`robot.py:1658-1749`） |
| M-11 | `api/view_batch_api.html` | （1）`GeometricRobotView(robots)` で直接作るときは、全ロボットが同じ `GeometricLayer` を共有していなければならない。違えば `ValueError`（`robot_view.py:89-90`）。（2）View とロボット単体は状態を共有する。`view.robots[i].set_dof_positions(...)` と View の操作を混ぜてもよい（`robot_view.py:9-11`）。（3）View の `set_dof_positions` は、`limit_policy` に関係なく可動範囲で切り詰める（`robot_view.py:422`）。1 行 `(M,)` を渡すと全台に同じ値が入る。（4）`check_collisions_batch` / `compute_clearances_batch` は、`collision_backend` が何であっても Newton で判定する（`robot_view.py:503-552`）。（5）入力には `wp.array` も NumPy 配列も使える。中で float64 の NumPy に変換される（`robot_view.py:48-50`）。float32 でもよい |
| M-12 | `api/robot_api.html` の既存の節「書込先・flush_to_usd・refresh・close」に足す | （1）`close()` は 2 回呼んでもよい。2 回目は何もしない。close の後のロボットは再利用できない。作り直す。（2）`close()` を呼ばずに新しいステージを開くと、毎フレームの更新処理がそれを検知して購読を止める（`robot.py:1926-1933`）。それ以降の API 呼び出しの動作は保証されない。（3）自動で作った `GeometricScene` は close で閉じる。外から渡した scene は、そのロボットの登録を外すだけ（`robot.py:1994-1999`）。（4）`set_dof_limits` で変えた可動範囲は、再構築されるとモデルの値に戻る（`robot.py:769`） |
| M-13 | `api/index.html`（新しい節「例外」） | 主な例外（ソースの `raise` から）：`ValueError`（引数の値が不正、prim がない、剛体をつなぐ Joint が見つからない、可動範囲外で `limit_policy="error"`、など）、`KeyError`（DOF・リンク・関節・コンポーネント・ソルバーの名前がない）、`NotImplementedError`（未対応の Joint で `unsupported_joints="error"`、`usd_reader.py:586`）、`RuntimeError`（パラメータから作ったロボットで VariantSet 系の API を呼んだ、閉じた scene を使った）、`FileNotFoundError`（コライダーのレイヤーが開けない）、`GeometricStructureChangedError`（再構築の前に作った IK ソルバーや View を使った） |
| M-14 | `api/model_ik_command_api.html` `read_articulation` の節 | 既存の USD から読んだときの名前の決まり：リンク名は剛体 prim の名前、関節名は Joint prim の名前。重なったら 2 個目から `_0`、`_1`、…を付ける（`usd_reader.py:162-168`、`:779`、`:815`）。ワールドにつながる側のリンク名は `"world"`（`:60`） |
| M-15 | `docs/howto_recipes.html` レシピ 3 | 「root FREE joint」が何かを書く。Newton 側で、各ロボットの根リンクを 6 自由度の自由関節でワールドにつないでいる（`newton_backend.py:837-843`）。`set_world_poses` は、この関節の値を変えるので、モデルを作り直さずに反映される |
| M-16 | `docs/README.md` | 末尾の表にある `explanation_architecture.md` / `howto_recipes.md` / `reference_api.md` へのリンクが切れている（ファイルは `docs/old/` にある）。リンク先を `old/...` に直す |

---

## 4. ソースからは決まらないこと（実機で確かめてから書く）

| ID | 何が決まらないか | 確かめ方 | 書く場所 |
|---|---|---|---|
| U-01 | **毎フレーム関節値を変えて動かす書き方。** ドキュメントには「ホットパス」「1000 Hz 制御ループ」とあるのに、毎フレーム駆動する例が 1 つもない。デモ（`demo/demo_01_*.py:202-204`、`demo_05_*.py:170-172`）は、async のループで `await app.next_update_async()` を挟んで回している。ソース上は、Fabric に書いた姿勢を毎フレーム書き直してはいない（`_push` は値が変わったときだけ書き、`_on_update` が書き直すのは USD に書いた直後の 2〜3 フレームだけ）。そのため、Play=ON の間、書いた姿勢は次のフレームにもそのまま残るはず。ただし、それを実機で確かめた記述がない | （1）`write_target="fabric"`（既定）のロボットで、Play=ON と Stop のそれぞれについて、`set_dof_positions` を 1 回だけ呼び、続けて 60 フレーム `next_update_async()` を回す。（2）1 回目の `next_update_async()` の後（＝1 フレーム目）と 60 回目の後（＝60 フレーム目）に `GeometricFabricWriter.read_world()` で全リンクの姿勢を読み、行列の要素の差の最大値が 1e-6 以下なら「保たれた」とする。画面の確認として、同じ 2 時点の Viewport のスクリーンショットを撮り、目で見て姿勢が同じかを比べる（画像は `review_checks/` に置き、ドキュメントには載せない）。（3）別に、Play=ON と Stop のそれぞれについて、更新イベントの購読（`get_update_event_stream().create_subscription_to_pop`）のコールバックから、毎フレーム 1 軸目を `0.5 * sin(フレーム番号 * 0.1)` [rad] にして `set_dof_positions` を呼ぶ。各フレームで、コールバックの中で `set_dof_positions` を呼んだ直後に `read_world()` を読み、それと `robot.get_link_world_matrices()`（Fabric に書かれているリンクの分）を比べ、要素の差の最大値が 1e-6 以下なら「指令どおり」とする | `docs/howto_recipes.html` にレシピ 11「毎フレーム駆動」を足す。async ループ版と更新イベント購読版の両方を載せ、確認の結果を書く。（2）で保たれなかった場合は、「値を変えないフレームでも毎フレーム `set_dof_positions` を呼び直す必要がある」とレシピに書き、保たれなかった条件（Play / Stop）も書く。U-01 は結果がどうであっても「要判断」には移さず、レシピに書くだけにする（ソースは変えない） |
| U-02 | **`metersPerUnit` が 1 でないステージでの動作。** ソースは単位を変換しない（R-08）。一方で、`_set_gap` の `+1e-4`（`newton_backend.py:1186`）や、`ignore_touching_pairs` の直動関節の既定範囲 ±0.5（`robot.py:1709-1711`）は、m を前提とした絶対値になっている | `metersPerUnit=0.01`（cm）のステージで、レシピ 2 相当を行う。ロボットのリンク表面から 5 ステージ単位（＝5 cm）離れた位置に障害物を置き、`compute_clearances(max_distance=10)` を呼ぶ。結果は次の 2 通りに分ける。**場合 A**：`separation` が 4.5〜5.5（形状の近似による誤差を含む）なら、単位は換算されていない（R-08 のとおり）。**場合 B**：それ以外（例：0.05 や 500）なら、ソースのどこかで単位が換算されている。原因の箇所を調べる。あわせて、同じ cm のステージで次の 2 つも測る：（a）直動関節を 5 にしたとき、子リンクが 5 ステージ単位動くか、（b）`GeometricVisualStyle(link_radius=2.5)` で作ったリンクの表示半径が 2.5 ステージ単位か。そのうえで、ドキュメントの長さの単位の記述の全部（R-08 で直した所に加え、M-03 の「寸法はステージの単位」など、ほかの項目で書いた所も含む）を、観測した挙動に合わせて直し、報告に書く。原因が拡張のソースの外（Newton など）にあった場合は、その箇所（パッケージ名と関数名）を報告に書き、ドキュメントには観測した挙動だけを書く。場合 B では、右の欄の判断はしない（U-02 はここで終わり） | 場合 A のときだけ、0.4 の「要判断の決め方」で決める。見込みでは決めず、換算を実際に作ってみて行数を数え、テストを回してから決める（条件を満たさなければ変更を戻す）。**ソースを直す**なら、`metersPerUnit` で換算するようにし、ドキュメントの長さの単位を全部「m」に統一する。**ドキュメントを直す**なら、次の 2 つを行う。（1）冒頭（ポータルと `api/index.html`）に「`metersPerUnit=1` のステージ専用」と明記する。（2）全ページ（もともと正しく書いてあった `api/index.html` と解説も含む）の長さの単位の記述を、次のとおり置き換える：長さ「ステージの長さ単位（`metersPerUnit=1` のとき m）」→「m（`metersPerUnit=1` のステージ専用）」、速度「ステージの長さ単位/s」→「m/s」、URDF の添え書き →「URDF の値は m としてそのまま使う」 |

---

## 5. 照合の結果、読み手の勘違いだった項目（対応不要）

以下は、ドキュメントを読んだ段階で「分からない」とした項目のうち、実際にはドキュメントの記述で足りていたもの。直さなくてよい。

- `transforms` の import 元が、リファレンス（`model.transforms`）とレシピ（`from myext.robot.geometric_newton import transforms`）で違う点：どちらの書き方でも同じものが import できる（R-05 の引数の誤りは別）。
- `normal` の「A から B を押す方向」：A→B と読めば正しく、ソースと一致する。ただし、読み違えを防ぐため、M-06 の (3) のとおり「A→B」と明記する（M-06 は欠落として扱う）。

以上
