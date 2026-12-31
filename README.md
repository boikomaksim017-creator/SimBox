# SimBox

Интерактивная 2D-песочница на C++17. Запускайте шары, меняйте направление броска и наблюдайте за столкновениями с другими шарами и стенками. В сцене помещается до 128 шаров. Физика работает с фиксированным шагом 1/120 секунды.

![Окно SimBox с шестью шарами и панелью управления](docs/simbox.png)

## Запуск в Windows x64

Откройте [релизы SimBox](https://github.com/boikomaksim017-creator/SimBox/releases), скачайте `SimBox.exe` из раздела **Assets** и запустите файл. Для игры нужен видеодрайвер с поддержкой OpenGL 3.2. Установка CMake для запуска готовой версии не требуется.

Чтобы проверить загрузку, выполните в PowerShell `Get-FileHash .\SimBox.exe -Algorithm SHA256` и сравните результат с `SHA256SUMS.txt` из того же релиза.

## Управление

Нажмите левую кнопку мыши на свободном месте, проведите в сторону броска и отпустите. Чем длиннее линия, тем выше начальная скорость. Щелчок без движения добавит неподвижный шар. Правая кнопка отменяет бросок.

| Клавиша | Действие |
| --- | --- |
| Пробел | Пауза или продолжение |
| G | Включить или выключить гравитацию |
| R | Вернуть начальную сцену из шести шаров |
| C | Убрать все шары |

## О проекте

[Философия игры](PHILOSOPHY.md) · [Инструкции для агентов и проверки](AGENTS.md) · [Лицензии сторонних компонентов](THIRD_PARTY_NOTICES.txt)

## Сборка

Нужны CMake 3.20 или новее, компиляторы C и C++17 и видеодрайвер с OpenGL 3.2. При первой настройке CMake скачает GLFW 3.4 и Dear ImGui 1.91.9b. Команды выполняются из корня проекта.

На Windows с Visual Studio 2022 установите компонент «Разработка классических приложений на C++». В PowerShell выполните

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
.\build\Release\SimBox.exe
```

На Ubuntu или Debian с X11 выполните

```sh
sudo apt install build-essential cmake xorg-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
./build/SimBox
```

## Тесты без графических зависимостей

Для работы с одной физической моделью можно отключить графическую часть. В этом режиме CMake не скачивает библиотеки.

```sh
cmake -S . -B build-core -DSIMBOX_BUILD_APP=OFF
cmake --build build-core --config Release
ctest --test-dir build-core -C Release --output-on-failure
```
