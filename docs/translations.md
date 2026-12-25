English · [한국어](translations_KO.md)

# Texts in the language of the reader

The source holds English. What a person reads on a screen can be shown in Korean, from one table per repository. A program picks the language when it starts; robots started by systemd have no `LANG`, so they print English.

```mermaid
flowchart LR
  T["lang/ko.json<br/>of each repo"] -- "srf_engine_translations()" --> A["the program"]
  L["--lang, else the choice of the app,<br/>else LC_ALL · LC_MESSAGES · LANG"] --> A
  A -- "tr()" --> S["terminal · screen<br/>in Korean or English"]
  A --> R["rosout · recordings · service answers<br/>always English"]
```

## Writing a text

```cpp
#include "srf_engine/util/i18n.hpp"
using namespace srf_engine::i18n;

int main(int argc, char** argv) {
  set_language(choose_language());                       // once, first; without it everything is English

  std::printf(tr("Files: %d\n"), count);                 // the format, translated
  std::string line = text("Files: %d", count);           // the finished text
  button.setText(tr("Resume", "playback"));              // a word that differs by place
  logger().info("battery %.1f V", volts);                // nothing to do: console translated, rosout English
  throw Error("cannot open: %s", path.c_str());          // what() is English, local_message(error) is for the screen
}
```

`lang/ko.json` of the repository:

```json
{
  "Files: %d": "파일: %d개",
  "playback|Resume": "이어서 재생",
  "cannot open: %s": "열 수 없다: %s"
}
```

and one line in its CMakeLists.txt, after the library: `srf_engine_translations(my_library)`. Apps that link the library get its texts without doing anything.

- The compiler still checks the values of `printf(tr("…"), …)` and `text("…", …)`. A translation may change their order with `%2$s`. One that takes other values is not used; the English text appears.
- For texts in a `constexpr` table write `tr_later("…")` there and `tr(row.text)` where it is shown.
- A gateway that answers people in different languages makes an `InLanguage in("ko");` for the answer: until it goes away, this thread uses that language.
- `throw Error(…)` is a `std::runtime_error`. For another type: `throw ErrorOf<std::invalid_argument>("…%s", …)`. Everyone who caught that type still catches it.
- Looking up a text takes no lock. A log line costs the same as before in English and about 0.3 µs more in Korean (0.45 → 0.78 µs, measured on a PC).

## Viewer plugins

The table is the same `lang/ko.json`; the viewers bring the texts of all repositories together.

| Viewer | Text | Title of a tab or panel |
|---|---|---|
| Web | `import { tr } from '../i18n.js'`, then `tr('Files: %s', count)`. In the components of the web viewer (`artifacts/web/src`): `t('Files', '파일')`, both languages side by side, not in the table | `tr('…')`; give `addView` an `id`, which stays the same in every language |
| Qt | `QObject::tr("Files: %1").arg(count)` | `tr_later("…")`, the viewer translates it |
| Terminal | `tr("…")`, `text("…", …)` | `tr("…")` |

The web page takes its language from `?lang=`, else from the browser.

## What is not translated

Names that are typed or searched for (topics, nodes, services, parameters, options, files, apps, units), the words of ROS (topic, node, frame, scan, odom, TF, costmap, QoS), table heads and values that scripts read, and everything that leaves the program or stays (rosout, recordings, answers).

## Korean wording

Sentences that ask the reader to do something end in "-하세요", others in "-다". Buttons and states are short nouns. "App" is "앱" on screens. Put values after a colon, so that no particle depends on them.

## Checking

```bash
python3 srf-engine/tools/check_translations.py my_repo [other_repo ...]
```

It lists texts without a translation, translations nobody uses, different placeholders, Korean left in the source, and the same English translated differently in the other repositories.
