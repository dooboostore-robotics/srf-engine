English · [한국어](translations_KO.md)

# Texts in the language of the reader

The source holds keys. The texts are in `configs/lang/` of each repository, one YAML file per language, and the terminal, the Qt viewer and the web viewer all read them. A program picks the language when it starts, and may change it later; robots started by systemd have no `LANG`, so they print English.

```mermaid
flowchart LR
  T["configs/lang/*.yaml<br/>of each viewer plugin"] -- "host.add_lang(folder)" --> A["the program"]
  P["configs/lang/*.yaml<br/>of the project"] -- "lang: in app.yaml" --> A
  B["configs/lang/*.yaml<br/>of libraries without a screen"] -- "built in" --> A
  L["--lang, else the choice of the app,<br/>else LC_ALL · LC_MESSAGES · LANG"] --> A
  A -- "tr()" --> S["terminal · screen<br/>in the language of the reader"]
  A --> R["logs · rosout · recordings · service answers<br/>always English"]
```

## Writing a text

```cpp
#include "srf_engine/util/i18n/in_language.hpp"
using namespace srf_engine::i18n;

int main(int argc, char** argv) {
  set_language(choose_language());                       // first; without it everything is English. A later call changes the language of every tr() after it

  std::string line = text("my_repo.files.found", count); // the finished text
  button.setText(tr("my_repo.player.resume"));           // a text without values
  logger().info("battery %.1f V", volts);                // nothing to do: logs are English, on the console too
  throw Error("my_repo.files.cannot_open", path);        // what() is English, local_message(error) is for the screen
}
```

The files of the repository. The name of a file is its language, so a new language is one more file (`ja.yaml`):

```yaml
# configs/lang/default.yaml   the English original. A text that a language lacks comes from here
translation:
  "my_repo.files.found": "Files: %d"
  "my_repo.files.cannot_open": "cannot open: %s"
  "my_repo.player.resume": "Resume"
```

```yaml
# configs/lang/en.yaml
extends: ./default.yaml
```

```yaml
# configs/lang/ko.yaml
extends: ./default.yaml
translation:
  "my_repo.files.found": "파일: %d개"
  "my_repo.files.cannot_open": "열 수 없다: %s"
  "my_repo.player.resume": "이어서 재생"
```

How a program gets them:

| Whose texts | How |
|---|---|
| A project | `lang: ./lang` in its `app.yaml`, and `options.lang = config.lang();` where the App is made (as `packages`). Nothing in CMake |
| A viewer plugin | The plugin gives its folder first of all: `host.add_lang(MY_REPO_LANG)` in `configure()` (web) or `initialize()` (Qt), `app.add_lang(MY_REPO_LANG)` in `install()` (terminal). Who registers the plugin does nothing |
| A library that also speaks without a screen (robots, command lines) | `srf_engine_translations(my_library)` in its CMakeLists.txt puts them into the program, so an error can be read on a machine that has only the program |

They all end in `i18n::add_folder(folder)` (`util/i18n/table.hpp`), which reads the folder while the program runs: a changed text needs a restart and no build. Where two folders have the same key the later one wins, so a project can reword a library or bring one more language. A language nobody has texts for shows the English ones; when a folder with it comes later, it is that language from then on.

- A key is `<repository>.<where>.<what>`. It starts with the name of the repository because the tables of all repositories become one in a program.
- Every text takes one line, in double quotes. A translation may change the order of the values with `%2$s`. One that takes other values is not used; the English text appears.
- Values print by their own type, so `%d` prints every integer and a wrong letter cannot read wrong memory. The compiler does not know the texts any more: `tools/check_translations.py` counts the values, as a test of the build. `printf(tr("key"), value)` gets a warning from the compiler; use `text("key", value)`.
- For texts in a `constexpr` table write `tr_later("key")` there and `tr(row.text)` where it is shown.
- A text that goes to another App, or is also a name, is sent as `english("key")`. `tr(text)` finds the translation of an English original too. A text with values goes as `english("key") + ": " + name`, and `received(text)` translates it piece by piece where it is shown (the pieces end at `: `, ` (`, `)`, ` → `, ` / ` and a new line).
- A gateway that answers people in different languages makes an `InLanguage in("ko");` for the answer: until it goes away, this thread uses that language.
- `throw Error(…)` is a `std::runtime_error`. For another type: `throw ErrorOf<std::invalid_argument>("key", …)`. Everyone who caught that type still catches it.
- Looking up a text takes no lock.

## Viewer plugins

The files are the same; the viewers bring the texts of all repositories together.

| Viewer | Text | Title of a tab or panel |
|---|---|---|
| Web | `import { say, t, tr } from '../i18n.js'`. `t('my_repo.files.found', count)` (`%s` and `%d`) is the text in every language; the helpers (`row`, `button`, `setLevel`, `host.toast` …) take it, `say(node, t('…'))` writes it on an element and `say(node, t('…'), 'title')` as its title. The page shows one language and changes it at once. Put together: ``t((tr) => `${name}: ${tr('…')}`)``. `tr('…')` alone is one string in the language of now: only for a canvas and `confirm()` | `t('…')`; give `addView` an `id`, which stays the same in every language |
| Qt | `QObject::tr("my_repo.files.found").arg(count)`, with `%1` in the text. That is for a text that is written again and again. One that is written once: `say(new QLabel(panel), "my_repo.player.resume")`, `say(button, "…", "toolTip")` (the name of the Qt property), and `on_language(owner, [=] { … })` for the rest (header of a table, items of a box, a text with values). They write it again when the language changes (`srf_viz/qt/translator.hpp`) | `english("…")`: the title is also a name (`--tab`). The viewer translates it |
| Terminal | `tr("…")`, `text("…", …)` while drawing. What is given once (menu items, sections, map layers, tools) takes the key, `tr_later("…")`, or a function | `tr_later("…")` |

The web page takes its language from `?lang=`, else from the browser.

## What is not translated

Names that are typed or searched for (topics, nodes, services, parameters, options, files, apps, units), the words of ROS (topic, node, frame, scan, odom, TF, costmap, QoS), table heads and values that scripts read, and everything that leaves the program or stays (logs, rosout, recordings, answers).

## Korean wording

Sentences that ask the reader to do something end in "-하세요", others in "-다". Buttons and states are short nouns. "App" is "앱" on screens. Put values after a colon, so that no particle depends on them.

## Checking

```bash
python3 srf-engine/tools/check_translations.py my_repo
```

It lists keys that do not exist, keys nobody uses, texts without a translation, different placeholders, calls with too many or too few values, texts without a key, and Korean left in the source (`--korean` only counts that).
