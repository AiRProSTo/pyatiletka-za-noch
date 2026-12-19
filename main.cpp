#include <algorithm>
#include <array>
#include <chrono>
#include <clocale>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <numeric>
#include <queue>
#include <random>
#include <stdexcept>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <fstream>
#include <filesystem>

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0601
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <windowsx.h>
#include <commdlg.h>
#else
#include <unistd.h>
#endif

namespace {

#ifndef _WIN32
// Цветной вывод включается только для интерактивного терминала.
bool g_useColor = false;

bool enableColorOutput() {
    const char* terminal = std::getenv("TERM");
    return ::isatty(STDOUT_FILENO) != 0 && terminal != nullptr &&
           std::string(terminal) != "dumb";
}

void printStyled(const std::string& value, const char* style) {
    if (g_useColor) {
        std::cout << style << value << "\033[0m";
    } else {
        std::cout << value;
    }
}
#endif

// Направления обхода: вверх, вправо, вниз, влево.
enum Direction { UP = 0, RIGHT = 1, DOWN = 2, LEFT = 3 };

constexpr std::array<int, 4> DR{{-1, 0, 1, 0}};
constexpr std::array<int, 4> DC{{0, 1, 0, -1}};
constexpr std::array<int, 4> OPPOSITE{{DOWN, LEFT, UP, RIGHT}};

struct Cell {
    // У каждой клетки изначально закрыты все четыре стены.
    std::array<bool, 4> walls{{true, true, true, true}};
};

struct SearchResult {
    int cost = 0;
    std::vector<int> order;
    bool found = false;
    std::vector<int> path;
    std::size_t expanded = 0;
    int distance = -1;
    double elapsedMs = 0.0;
};

class DisjointSet {
public:
    explicit DisjointSet(int n) : parent_(n), rank_(n, 0) {
        std::iota(parent_.begin(), parent_.end(), 0);
    }

    int find(int x) {
        if (parent_[x] != x) {
            parent_[x] = find(parent_[x]);
        }
        return parent_[x];
    }

    bool unite(int a, int b) {
        a = find(a);
        b = find(b);
        if (a == b) {
            return false;
        }
        if (rank_[a] < rank_[b]) {
            std::swap(a, b);
        }
        parent_[b] = a;
        if (rank_[a] == rank_[b]) {
            ++rank_[a];
        }
        return true;
    }

private:
    std::vector<int> parent_;
    std::vector<int> rank_;
};

class Maze {
public:
    Maze(int rows, int cols)
        : rows_(validateSize(rows)), cols_(validateSize(cols)),
          cells_(rows_, std::vector<Cell>(cols_)), rng_(std::random_device{}()) {}

    int start() const { return start_; }
    int goal() const { return goal_; }
    int weight(int v) const { return weights_.at(v); }
    void endpoints(int a, int b) {
        if (a < 0 || b < 0 || a >= rows_*cols_ || b >= rows_*cols_)
            throw std::invalid_argument("Клетка вне поля");
        start_ = a;
        goal_ = b;
    }
    void setWeight(int v, int w) {
        if (w < 1 || w > 9) throw std::invalid_argument("Вес вне диапазона");
        weights_.at(v) = w;
    }
    void openPassage(int v, int d) {
        if (v < 0 || v >= rows_*cols_ || d < 0 || d > 3 ||
            !inside(v/cols_ + DR[d], v%cols_ + DC[d]))
            throw std::invalid_argument("Недопустимый проход");
        if (hasWall(v/cols_,v%cols_,d)) removeWall(v/cols_,v%cols_,d);
    }
    const auto& openings() const { return openings_; }
    void save(const std::filesystem::path& file) const {
        std::ofstream out(file);
        out << "MAZE1 " << rows_ << ' ' << cols_ << ' ' << start_ << ' ' << goal_ << '\n';
        for (int v=0; v<rows_*cols_; ++v) {
            int mask=0;
            for (int d=0; d<4; ++d)
                if (hasWall(v/cols_,v%cols_,d)) mask |= 1<<d;
            out << mask << ' ' << weight(v) << '\n';
        }
        out.close();
        if (!out) throw std::runtime_error("Не удалось записать файл");
    }
    static Maze load(const std::filesystem::path& file) {
        std::ifstream in(file);
        std::string tag;
        int r,c,a,b;
        const std::runtime_error bad("Файл недоступен или повреждён");
        if (!(in >> std::setw(8) >> tag >> r >> c >> a >> b) || tag!="MAZE1") throw bad;
        Maze m(r,c);
        m.endpoints(a,b);
        for (int v=0; v<r*c; ++v) {
            int mask,w;
            if (!(in >> mask >> w) || mask<0 || mask>15) throw bad;
            m.setWeight(v,w);
            for (int d=0; d<4; ++d)
                m.cells_[v/c][v%c].walls[d] = (mask & (1<<d)) != 0;
        }
        char extra;
        if (in >> extra || !in.eof()) throw bad;
        for (int y=0;y<r;++y) for (int x=0;x<c;++x) for (int d=0;d<4;++d) {
            int ny=y+DR[d], nx=x+DC[d];
            bool wall=m.hasWall(y,x,d);
            if (m.inside(ny,nx) ? wall!=m.hasWall(ny,nx,OPPOSITE[d]) : !wall) throw bad;
        }
        return m;
    }

    int rows() const { return rows_; }
    int cols() const { return cols_; }
    bool hasWall(int row, int col, int direction) const {
        return cells_[row][col].walls[direction];
    }

    // Генерация методом поиска в глубину (итеративный DFS).
    void generateDepthFirst() {
        reset();

        std::vector<std::vector<bool>> visited(rows_, std::vector<bool>(cols_, false));
        std::vector<std::pair<int, int>> stack;
        stack.emplace_back(0, 0);
        visited[0][0] = true;

        while (!stack.empty()) {
            const auto [r, c] = stack.back();
            std::vector<int> available;

            for (int dir = 0; dir < 4; ++dir) {
                const int nr = r + DR[dir];
                const int nc = c + DC[dir];
                if (inside(nr, nc) && !visited[nr][nc]) {
                    available.push_back(dir);
                }
            }

            if (available.empty()) {
                stack.pop_back();
                continue;
            }

            std::uniform_int_distribution<int> pick(0, static_cast<int>(available.size()) - 1);
            const int dir = available[pick(rng_)];
            const int nr = r + DR[dir];
            const int nc = c + DC[dir];

            removeWall(r, c, dir);
            visited[nr][nc] = true;
            stack.emplace_back(nr, nc);
        }
    }

    // Генерация алгоритмом Краскала через систему непересекающихся множеств.
    void generateKruskal() {
        reset();

        struct Edge {
            int first;
            int second;
            int direction;
        };

        std::vector<Edge> edges;
        edges.reserve(static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_) * 2);

        for (int r = 0; r < rows_; ++r) {
            for (int c = 0; c < cols_; ++c) {
                const int current = id(r, c);
                if (c + 1 < cols_) {
                    edges.push_back({current, id(r, c + 1), RIGHT});
                }
                if (r + 1 < rows_) {
                    edges.push_back({current, id(r + 1, c), DOWN});
                }
            }
        }

        std::shuffle(edges.begin(), edges.end(), rng_);
        DisjointSet sets(rows_ * cols_);

        for (const Edge& edge : edges) {
            if (sets.unite(edge.first, edge.second)) {
                const int r = edge.first / cols_;
                const int c = edge.first % cols_;
                removeWall(r, c, edge.direction);
            }
        }
    }

    // Поиск кратчайшего пути в невзвешенном лабиринте с помощью BFS.
    SearchResult solveBFS() const {
        const auto started = std::chrono::steady_clock::now();
        const int total = rows_ * cols_;
        const int start = start_;
        const int goal = goal_;

        std::vector<int> parent(total, -1);
        std::vector<bool> visited(total, false);
        std::queue<int> queue;
        queue.push(start);
        visited[start] = true;

        SearchResult result;
        while (!queue.empty()) {
            const int current = queue.front();
            queue.pop();
            ++result.expanded;
            result.order.push_back(current);

            if (current == goal) {
                result.found = true;
                break;
            }

            for (int next : neighbors(current)) {
                if (!visited[next]) {
                    visited[next] = true;
                    parent[next] = current;
                    queue.push(next);
                }
            }
        }

        if (result.found) {
            result.path = restorePath(parent, start, goal);
            result.distance = static_cast<int>(result.path.size()) - 1;
            for (int i=1;i<=result.distance;++i) result.cost += weight(result.path[i]);
        }

        const auto finished = std::chrono::steady_clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(finished - started).count();
        return result;
    }

    // Поиск A* с манхэттенской эвристикой.
    SearchResult solveAStar() const {
        const auto started = std::chrono::steady_clock::now();
        const int total = rows_ * cols_;
        const int start = start_;
        const int goal = goal_;
        const int infinity = std::numeric_limits<int>::max();

        struct QueueEntry {
            int f;
            int g;
            int vertex;
        };
        struct Compare {
            bool operator()(const QueueEntry& a, const QueueEntry& b) const {
                if (a.f != b.f) return a.f > b.f;
                return a.g < b.g;
            }
        };

        std::priority_queue<QueueEntry, std::vector<QueueEntry>, Compare> open;
        std::vector<int> gScore(total, infinity);
        std::vector<int> parent(total, -1);
        std::vector<bool> closed(total, false);

        gScore[start] = 0;
        open.push({heuristic(start, goal), 0, start});

        SearchResult result;
        while (!open.empty()) {
            const QueueEntry entry = open.top();
            open.pop();
            const int current = entry.vertex;

            // Игнорируем устаревшие записи очереди.
            if (entry.g != gScore[current] || closed[current]) {
                continue;
            }

            closed[current] = true;
            ++result.expanded;
            result.order.push_back(current);

            if (current == goal) {
                result.found = true;
                break;
            }

            for (int next : neighbors(current)) {
                if (closed[next]) {
                    continue;
                }

                const int tentativeG = gScore[current] + weight(next);
                if (tentativeG < gScore[next]) {
                    gScore[next] = tentativeG;
                    parent[next] = current;
                    const int f = tentativeG + heuristic(next, goal);
                    open.push({f, tentativeG, next});
                }
            }
        }

        if (result.found) {
            result.path = restorePath(parent, start, goal);
            result.distance = static_cast<int>(result.path.size()) - 1;
            for (int i=1;i<=result.distance;++i) result.cost += weight(result.path[i]);
        }

        const auto finished = std::chrono::steady_clock::now();
        result.elapsedMs = std::chrono::duration<double, std::milli>(finished - started).count();
        return result;
    }

#ifndef _WIN32
    // Наглядный консольный вывод для Linux/macOS.
    void print(const std::vector<int>& path = {}) const {
        constexpr const char* WALL_STYLE = "\033[96;1m";   // яркий голубой
        constexpr const char* AXIS_STYLE = "\033[90m";     // серый
        constexpr const char* START_STYLE = "\033[92;1m";  // зелёный
        constexpr const char* GOAL_STYLE = "\033[91;1m";   // красный
        constexpr const char* PATH_STYLE = "\033[93;1m";   // жёлтый

        std::vector<bool> onPath(rows_ * cols_, false);
        for (int vertex : path) {
            if (vertex >= 0 && vertex < rows_ * cols_) {
                onPath[vertex] = true;
            }
        }

        std::cout << "\n  ЛАБИРИНТ " << rows_ << " x " << cols_ << "\n";

        // Нумерация столбцов помогает ориентироваться в больших лабиринтах.
        std::cout << "    ";
        for (int c = 0; c < cols_; ++c) {
            std::ostringstream label;
            label << std::setw(3) << c << ' ';
            printStyled(label.str(), AXIS_STYLE);
        }
        std::cout << '\n';

        for (int r = 0; r < rows_; ++r) {
            // Верхние стены клеток.
            std::cout << "    ";
            for (int c = 0; c < cols_; ++c) {
                printStyled("+", WALL_STYLE);
                const bool wall = cells_[r][c].walls[UP];
                printStyled(wall ? "---" : "   ", WALL_STYLE);
            }
            printStyled("+", WALL_STYLE);
            std::cout << '\n';

            // Номер строки и содержимое клеток между вертикальными стенами.
            std::ostringstream rowLabel;
            rowLabel << std::setw(2) << std::setfill('0') << r << "  ";
            printStyled(rowLabel.str(), AXIS_STYLE);

            for (int c = 0; c < cols_; ++c) {
                printStyled(cells_[r][c].walls[LEFT] ? "|" : " ", WALL_STYLE);
                const int vertex = id(r, c);
                if (vertex == start_) {
                    printStyled(start_==goal_ ? "S/E" : " S ", START_STYLE);
                } else if (vertex == goal_) {
                    printStyled(" E ", GOAL_STYLE);
                } else if (onPath[vertex]) {
                    printStyled(" * ", PATH_STYLE);
                } else {
                    std::cout << (weight(vertex)>1 ? " "+std::to_string(weight(vertex))+" " : "   ");
                }
            }
            printStyled(cells_[r][cols_ - 1].walls[RIGHT] ? "|" : " ", WALL_STYLE);
            std::cout << '\n';
        }

        // Нижняя граница.
        std::cout << "    ";
        for (int c = 0; c < cols_; ++c) {
            printStyled("+", WALL_STYLE);
            const bool wall = cells_[rows_ - 1][c].walls[DOWN];
            printStyled(wall ? "---" : "   ", WALL_STYLE);
        }
        printStyled("+", WALL_STYLE);
        std::cout << "\n\n  Обозначения: ";
        printStyled(start_==goal_ ? "S/E" : " S ", START_STYLE);
        std::cout << " — старт; ";
        printStyled(" E ", GOAL_STYLE);
        std::cout << " — финиш; ";
        printStyled(" * ", PATH_STYLE);
        std::cout << " — найденный путь.\n";
        std::cout << "  Цифры показывают стоимость входа в клетку.\n";
    }
#endif

private:
    static int validateSize(int size) {
        if (size < 2 || size > 40) {
            throw std::invalid_argument("Размер лабиринта должен быть от 2 до 40.");
        }
        return size;
    }

    int rows_;
    int cols_;
    std::vector<std::vector<Cell>> cells_;
    int start_ = 0, goal_ = rows_*cols_-1;
    std::vector<int> weights_ = std::vector<int>(rows_*cols_,1);
    std::vector<std::pair<int,int>> openings_;
    mutable std::mt19937 rng_;

    bool inside(int r, int c) const {
        return r >= 0 && r < rows_ && c >= 0 && c < cols_;
    }

    int id(int r, int c) const {
        return r * cols_ + c;
    }

    void reset() {
        openings_.clear();
        cells_.assign(rows_, std::vector<Cell>(cols_));
    }

    void removeWall(int r, int c, int direction) {
        const int nr = r + DR[direction];
        const int nc = c + DC[direction];
        if (!inside(nr, nc)) {
            return;
        }
        openings_.emplace_back(id(r,c),direction);
        cells_[r][c].walls[direction] = false;
        cells_[nr][nc].walls[OPPOSITE[direction]] = false;
    }

    std::vector<int> neighbors(int vertex) const {
        const int r = vertex / cols_;
        const int c = vertex % cols_;
        std::vector<int> result;
        result.reserve(4);

        for (int dir = 0; dir < 4; ++dir) {
            if (!cells_[r][c].walls[dir]) {
                const int nr = r + DR[dir];
                const int nc = c + DC[dir];
                if (inside(nr, nc)) {
                    result.push_back(id(nr, nc));
                }
            }
        }
        return result;
    }

    int heuristic(int first, int second) const {
        const int r1 = first / cols_;
        const int c1 = first % cols_;
        const int r2 = second / cols_;
        const int c2 = second % cols_;
        return std::abs(r1 - r2) + std::abs(c1 - c2);
    }

    static std::vector<int> restorePath(const std::vector<int>& parent, int start, int goal) {
        std::vector<int> path;
        for (int current = goal; current != -1; current = parent[current]) {
            path.push_back(current);
            if (current == start) {
                break;
            }
        }
        std::reverse(path.begin(), path.end());
        if (path.empty() || path.front() != start) {
            return {};
        }
        return path;
    }
};

#if !defined(_WIN32) && !defined(MAZE_TEST)
int readInt(const std::string& prompt, int minValue, int maxValue) {
    while (true) {
        std::cout << prompt;
        std::string line;
        if (!std::getline(std::cin, line)) {
            throw std::runtime_error("Ввод завершён.");
        }

        std::istringstream input(line);
        int value = 0;
        char extra = '\0';
        if ((input >> value) && !(input >> extra)) {
            if (value >= minValue && value <= maxValue) {
                return value;
            }
            std::cout << "Введите число от " << minValue << " до " << maxValue << ".\n";
        } else {
            std::cout << "Некорректный ввод. Нужно целое число без дополнительных символов.\n";
        }
    }
}

void printMenu() {
    std::cout << "\n========== ГЕНЕРАТОР ЛАБИРИНТОВ =========="
              << "\n1. Создать новый лабиринт"
              << "\n2. Найти путь"
              << "\n3. Показать текущий лабиринт"
              << "\n4. Справка об алгоритмах"
              << "\n5. Сохранить   6. Загрузить   7. Старт и финиш"
              << "\n8. Вес клетки   9. Пошаговый режим вкл/выкл   10. Открыть проход"
              << "\n0. Выход"
              << "\n==========================================\n";
}

void printSearchResult(const SearchResult& result, const std::string& algorithmName) {
    std::cout << "\nАлгоритм поиска: " << algorithmName << '\n';
    if (!result.found) {
        std::cout << "Путь не найден.\n";
    } else {
        std::cout << "Путь найден.\n"
                  << "Число шагов: " << result.distance << ", стоимость " << result.cost << "\n";
    }
    std::cout << "Посещено/обработано клеток: " << result.expanded << '\n'
              << "Время поиска: " << std::fixed << std::setprecision(3)
              << result.elapsedMs << " мс\n";
}

void printHelp() {
    std::cout << "\nАЛГОРИТМЫ ГЕНЕРАЦИИ\n"
              << "DFS (Depth-First Search) — обходит лабиринт в глубину, "
                 "случайно выбирая следующую непосещённую клетку.\n"
              << "Краскал — перемешивает возможные соединения клеток и "
                 "добавляет те, которые не создают цикл.\n\n"
              << "АЛГОРИТМЫ ПОИСКА\n"
              << "BFS — поиск в ширину. Находит кратчайший путь в лабиринте "
                 "с одинаковой стоимостью переходов.\n"
              << "A* — использует стоимость уже пройденного пути и "
                 "манхэттенскую эвристику до цели.\n\n"
              << "S — старт, E — финиш. BFS минимизирует шаги, A* — стоимость входов.\n";
}

#endif
} // namespace

#ifndef MAZE_TEST
#ifdef _WIN32 // графическое приложение Windows без сторонних библиотек

namespace {

// Палитра приложения (тёмный графитовый фон и яркие акценты).
constexpr COLORREF C_BG          = RGB(10, 15, 27);
constexpr COLORREF C_PANEL       = RGB(18, 26, 43);
constexpr COLORREF C_PANEL_ALT   = RGB(23, 33, 53);
constexpr COLORREF C_SURFACE     = RGB(27, 39, 61);
constexpr COLORREF C_SURFACE_HI  = RGB(37, 53, 79);
constexpr COLORREF C_TEXT        = RGB(235, 242, 255);
constexpr COLORREF C_MUTED       = RGB(142, 158, 183);
constexpr COLORREF C_ACCENT      = RGB(89, 190, 255);
constexpr COLORREF C_ACCENT_DARK = RGB(35, 115, 180);
constexpr COLORREF C_GREEN       = RGB(91, 220, 164);
constexpr COLORREF C_RED         = RGB(255, 116, 128);
constexpr COLORREF C_GOLD        = RGB(255, 198, 92);
constexpr COLORREF C_WALL        = RGB(116, 157, 202);
constexpr COLORREF C_CELL_A      = RGB(24, 37, 58);
constexpr COLORREF C_CELL_B      = RGB(21, 32, 51);

constexpr int MIN_MAZE_SIZE = 2;
constexpr int MAX_MAZE_SIZE = 40;

enum ButtonId {
    BTN_NONE = 0,
    BTN_ROWS_MINUS,
    BTN_ROWS_PLUS,
    BTN_COLS_MINUS,
    BTN_COLS_PLUS,
    BTN_GEN_DFS,
    BTN_GEN_KRUSKAL,
    BTN_GENERATE,
    BTN_SEARCH_BFS,
    BTN_SEARCH_ASTAR,
    BTN_SOLVE,
    BTN_CLEAR_PATH
};

struct UiLayout {
    RECT sidebar{};
    RECT canvas{};
    RECT rowsMinus{};
    RECT rowsPlus{};
    RECT colsMinus{};
    RECT colsPlus{};
    RECT genDfs{};
    RECT genKruskal{};
    RECT generate{};
    RECT searchBfs{};
    RECT searchAStar{};
    RECT solve{};
    RECT clearPath{};
};

HWND g_window = nullptr;
HFONT g_fonts[4]{};
std::unique_ptr<Maze> g_maze;
std::vector<int> g_path;
SearchResult g_lastSearch;

int g_rows = 18;
int g_cols = 24;
int g_generationMethod = 0; // 0 — DFS, 1 — Kruskal
int g_lastGenerationMethod = 0;
int g_searchMethod = 0;     // 0 — BFS, 1 — A*
int g_hoverButton = BTN_NONE;
double g_generationMs = 0.0;
bool g_hasSearch = false;
std::string g_status = "Настройте размер и создайте первый лабиринт.";

RECT makeRect(int left, int top, int right, int bottom) {
    RECT result{left, top, right, bottom};
    return result;
}

int rectWidth(const RECT& r) { return r.right - r.left; }
int rectHeight(const RECT& r) { return r.bottom - r.top; }

std::wstring toWide(const std::string& text) {
    if (text.empty()) return {};
    const int count = MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, nullptr, 0);
    if (count <= 1) return {};
    std::wstring result(static_cast<std::size_t>(count), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, text.c_str(), -1, result.data(), count);
    result.pop_back();
    return result;
}

void fillRect(HDC dc, const RECT& rect, COLORREF color) {
    HBRUSH brush = CreateSolidBrush(color);
    FillRect(dc, &rect, brush);
    DeleteObject(brush);
}

void roundedRect(HDC dc, const RECT& rect, int radius, COLORREF fill,
                 COLORREF border = C_PANEL, int borderWidth = 0) {
    HBRUSH brush = CreateSolidBrush(fill);
    HPEN pen = borderWidth > 0 ? CreatePen(PS_SOLID, borderWidth, border)
                               : static_cast<HPEN>(GetStockObject(NULL_PEN));
    HGDIOBJ oldBrush = SelectObject(dc, brush);
    HGDIOBJ oldPen = SelectObject(dc, pen);
    RoundRect(dc, rect.left, rect.top, rect.right, rect.bottom, radius, radius);
    SelectObject(dc, oldBrush);
    SelectObject(dc, oldPen);
    DeleteObject(brush);
    if (borderWidth > 0) DeleteObject(pen);
}

void drawText(HDC dc, const std::string& value, RECT rect, COLORREF color,
              int fontIndex = 0, UINT flags = DT_LEFT | DT_VCENTER | DT_SINGLELINE) {
    const std::wstring wide = toWide(value);
    if (wide.empty()) return;
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, color);
    HGDIOBJ oldFont = SelectObject(dc, g_fonts[fontIndex]);
    DrawTextW(dc, wide.c_str(), static_cast<int>(wide.size()), &rect, flags);
    SelectObject(dc, oldFont);
}

void drawLine(HDC dc, int x1, int y1, int x2, int y2, COLORREF color, int width) {
    HPEN pen = CreatePen(PS_SOLID, width, color);
    HGDIOBJ oldPen = SelectObject(dc, pen);
    MoveToEx(dc, x1, y1, nullptr);
    LineTo(dc, x2, y2);
    SelectObject(dc, oldPen);
    DeleteObject(pen);
}

void drawButton(HDC dc, ButtonId id, const RECT& rect, const std::string& title,
                bool selected = false, bool primary = false, int fontIndex = 1) {
    COLORREF background = C_SURFACE;
    COLORREF border = C_SURFACE_HI;
    COLORREF text = C_TEXT;

    if (primary) {
        background = (g_hoverButton == id) ? RGB(109, 207, 255) : C_ACCENT_DARK;
        border = background;
        text = RGB(7, 22, 38);
    } else if (selected) {
        background = RGB(28, 76, 105);
        border = C_ACCENT;
        text = C_TEXT;
    } else if (g_hoverButton == id) {
        background = C_SURFACE_HI;
        border = RGB(78, 111, 153);
    }

    roundedRect(dc, rect, 12, background, border, 1);
    drawText(dc, title, rect, text, fontIndex, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}

UiLayout calculateLayout(int width, int height) {
    UiLayout layout;
    const int margin = 24;
    const int sideWidth = 316;
    const int top = 104;
    layout.sidebar = makeRect(margin, top, margin + sideWidth, height - margin);
    layout.canvas = makeRect(margin + sideWidth + 20, top, width - margin, height - margin);

    const int sx = layout.sidebar.left;
    const int sy = layout.sidebar.top;
    const int innerLeft = sx + 20;
    const int innerRight = layout.sidebar.right - 20;
    const int cardGap = 10;
    const int cardWidth = (innerRight - innerLeft - cardGap) / 2;
    const int cardTop1 = sy + 112;
    const int cardTop2 = sy + 222;

    layout.rowsMinus = makeRect(innerLeft + cardWidth - 57, cardTop1 + 31,
                                innerLeft + cardWidth - 32, cardTop1 + 56);
    layout.rowsPlus = makeRect(innerLeft + cardWidth - 29, cardTop1 + 31,
                               innerLeft + cardWidth - 4, cardTop1 + 56);
    layout.colsMinus = makeRect(innerLeft + cardWidth + cardGap + cardWidth - 57, cardTop1 + 31,
                                innerLeft + cardWidth + cardGap + cardWidth - 32, cardTop1 + 56);
    layout.colsPlus = makeRect(innerLeft + cardWidth + cardGap + cardWidth - 29, cardTop1 + 31,
                               innerLeft + cardWidth + cardGap + cardWidth - 4, cardTop1 + 56);

    layout.genDfs = makeRect(innerLeft, cardTop2, innerLeft + cardWidth, cardTop2 + 58);
    layout.genKruskal = makeRect(innerLeft + cardWidth + cardGap, cardTop2,
                                 innerRight, cardTop2 + 58);
    layout.generate = makeRect(innerLeft, sy + 291, innerRight, sy + 343);

    const int searchTop = sy + 405;
    layout.searchBfs = makeRect(innerLeft, searchTop, innerLeft + cardWidth, searchTop + 58);
    layout.searchAStar = makeRect(innerLeft + cardWidth + cardGap, searchTop,
                                  innerRight, searchTop + 58);
    layout.solve = makeRect(innerLeft, sy + 475, innerRight, sy + 527);
    layout.clearPath = makeRect(innerLeft, sy + 540, innerRight, sy + 579);
    return layout;
}

int hitTest(const UiLayout& l, POINT p) {
    if (PtInRect(&l.rowsMinus, p)) return BTN_ROWS_MINUS;
    if (PtInRect(&l.rowsPlus, p)) return BTN_ROWS_PLUS;
    if (PtInRect(&l.colsMinus, p)) return BTN_COLS_MINUS;
    if (PtInRect(&l.colsPlus, p)) return BTN_COLS_PLUS;
    if (PtInRect(&l.genDfs, p)) return BTN_GEN_DFS;
    if (PtInRect(&l.genKruskal, p)) return BTN_GEN_KRUSKAL;
    if (PtInRect(&l.generate, p)) return BTN_GENERATE;
    if (PtInRect(&l.searchBfs, p)) return BTN_SEARCH_BFS;
    if (PtInRect(&l.searchAStar, p)) return BTN_SEARCH_ASTAR;
    if (PtInRect(&l.solve, p)) return BTN_SOLVE;
    if (PtInRect(&l.clearPath, p)) return BTN_CLEAR_PATH;
    return BTN_NONE;
}

std::string milliseconds(double value) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(value < 10.0 ? 2 : 1) << value << " мс";
    return stream.str();
}

void drawStatCard(HDC dc, const RECT& rect, const std::string& label,
                  const std::string& value, COLORREF accent) {
    roundedRect(dc, rect, 11, C_PANEL_ALT, RGB(41, 58, 84), 1);
    RECT labelRect = makeRect(rect.left + 12, rect.top + 8, rect.right - 9, rect.top + 27);
    RECT valueRect = makeRect(rect.left + 12, rect.top + 29, rect.right - 9, rect.bottom - 6);
    drawText(dc, label, labelRect, C_MUTED, 3);
    drawText(dc, value, valueRect, accent, 1);
}

void drawSizeCard(HDC dc, const RECT& rect, const std::string& label, int value,
                  ButtonId minusId, ButtonId plusId, const RECT& minusRect, const RECT& plusRect) {
    roundedRect(dc, rect, 11, C_PANEL_ALT, RGB(41, 58, 84), 1);
    RECT labelRect = makeRect(rect.left + 12, rect.top + 7, rect.right - 8, rect.top + 26);
    drawText(dc, label, labelRect, C_MUTED, 3);
    RECT valueRect = makeRect(rect.left + 12, rect.top + 27, rect.left + 58, rect.bottom - 5);
    drawText(dc, std::to_string(value), valueRect, C_TEXT, 2);
    drawButton(dc, minusId, minusRect, "−", false, false, 1);
    drawButton(dc, plusId, plusRect, "+", false, false, 1);
}

void drawMarker(HDC dc, int cx, int cy, int cellSize, const std::string& label, COLORREF color) {
    const int size = std::max(12, cellSize * 58 / 100);
    RECT marker = makeRect(cx - size / 2, cy - size / 2, cx + size / 2, cy + size / 2);
    roundedRect(dc, marker, std::max(7, size / 3), color, color, 1);
    drawText(dc, label, marker, RGB(9, 20, 33), 3, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
}

enum Command { SaveFile=101, LoadFile, Animate, Pause, Step, Finish };
bool animated=false, paused=false, searching=false;
std::size_t cursorStep=0;
std::unique_ptr<Maze> frame;
std::vector<bool> visitedCells;
int gridX=0,gridY=0,pitch=0;
bool playing() { return frame || searching; }

void finishPlayback() {
    KillTimer(g_window,1);
    frame.reset();
    searching=false;
    paused=false;
    visitedCells.clear();
    if (g_hasSearch) g_path=g_lastSearch.path;
}

void nextStep() {
    if (frame) {
        const auto& edges=g_maze->openings();
        if (cursorStep==edges.size()) finishPlayback();
        else {
            auto [v,d]=edges[cursorStep++];
            frame->openPassage(v,d);
        }
    } else if (searching) {
        if (cursorStep==g_lastSearch.order.size()) finishPlayback();
        else visitedCells[g_lastSearch.order[cursorStep++]]=true;
    }
    InvalidateRect(g_window,nullptr,FALSE);
}

void beginPlayback(bool search) {
    if (!animated) return;
    cursorStep=0;
    searching=search;
    if (search) {
        visitedCells.assign(g_maze->rows()*g_maze->cols(),false);
        g_path.clear();
    } else frame=std::make_unique<Maze>(g_rows,g_cols);
    if (!SetTimer(g_window,1,30,nullptr)) finishPlayback();
}

void drawMaze(HDC dc, const RECT& area) {
    roundedRect(dc, area, 16, RGB(13, 21, 36), RGB(40, 58, 84), 1);

    if (!g_maze) {
        const int centerX = (area.left + area.right) / 2;
        const int centerY = (area.top + area.bottom) / 2;
        // Небольшая декоративная схема в пустом состоянии.
        const int cell = 28;
        const int ox = centerX - cell * 2;
        const int oy = centerY - cell * 2 - 25;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                RECT tile = makeRect(ox + c * cell + 2, oy + r * cell + 2,
                                     ox + (c + 1) * cell - 2, oy + (r + 1) * cell - 2);
                roundedRect(dc, tile, 5, ((r + c) % 2 == 0) ? C_SURFACE : C_PANEL_ALT);
            }
        }
        for (int k = 0; k < 4; ++k) {
            drawLine(dc, ox + k * cell, oy, ox + k * cell, oy + 4 * cell, C_WALL, 2);
            drawLine(dc, ox, oy + k * cell, ox + 4 * cell, oy + k * cell, C_WALL, 2);
        }
        RECT title = makeRect(area.left + 20, centerY + 45, area.right - 20, centerY + 76);
        drawText(dc, "Здесь появится ваш лабиринт", title, C_TEXT, 2,
                 DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        RECT subtitle = makeRect(area.left + 20, centerY + 80, area.right - 20, centerY + 108);
        drawText(dc, "Выберите параметры слева и нажмите «Создать лабиринт»",
                 subtitle, C_MUTED, 0, DT_CENTER | DT_VCENTER | DT_SINGLELINE);
        return;
    }

    const int rows = g_maze->rows();
    const int cols = g_maze->cols();
    const int availableWidth = std::max(1, rectWidth(area) - 70);
    const int availableHeight = std::max(1, rectHeight(area) - 70);
    int cellSize = std::min(availableWidth / cols, availableHeight / rows);
    cellSize = std::max(7, std::min(cellSize, 48));

    const int mazeWidth = cellSize * cols;
    const int mazeHeight = cellSize * rows;
    const int originX = area.left + (rectWidth(area) - mazeWidth) / 2;
    const int originY = area.top + (rectHeight(area) - mazeHeight) / 2;

    gridX=originX;
    gridY=originY;
    pitch=cellSize;
    const Maze& visible=frame ? *frame : *g_maze;
    HBRUSH cellBrushA = CreateSolidBrush(C_CELL_A);
    HBRUSH cellBrushB = CreateSolidBrush(C_CELL_B);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            RECT cellRect = makeRect(originX + c * cellSize, originY + r * cellSize,
                                     originX + (c + 1) * cellSize,
                                     originY + (r + 1) * cellSize);
            FillRect(dc, &cellRect, ((r + c) % 2 == 0) ? cellBrushA : cellBrushB);
            int v=r*cols+c;
            if (searching && visitedCells[v]) fillRect(dc,cellRect,C_ACCENT_DARK);
            if (visible.weight(v)>1) {
                fillRect(dc,cellRect,RGB(110+visible.weight(v)*12,66,54));
                if (searching && visitedCells[v]) fillRect(dc,cellRect,C_ACCENT_DARK);
                if (pitch>=14) drawText(dc,std::to_string(visible.weight(v)),cellRect,C_TEXT,3,
                    DT_CENTER|DT_VCENTER|DT_SINGLELINE);
            }
        }
    }
    DeleteObject(cellBrushA);
    DeleteObject(cellBrushB);

    // Маршрут рисуется под стенами, чтобы линии не перекрывали границы клеток.
    if (g_hasSearch && !g_path.empty()) {
        HPEN pathPen = CreatePen(PS_SOLID, std::max(3, cellSize / 5), C_GOLD);
        HGDIOBJ oldPen = SelectObject(dc, pathPen);
        for (std::size_t i = 1; i < g_path.size(); ++i) {
            const int r1 = g_path[i - 1] / cols;
            const int c1 = g_path[i - 1] % cols;
            const int r2 = g_path[i] / cols;
            const int c2 = g_path[i] % cols;
            const int x1 = originX + c1 * cellSize + cellSize / 2;
            const int y1 = originY + r1 * cellSize + cellSize / 2;
            const int x2 = originX + c2 * cellSize + cellSize / 2;
            const int y2 = originY + r2 * cellSize + cellSize / 2;
            MoveToEx(dc, x1, y1, nullptr);
            LineTo(dc, x2, y2);
        }
        SelectObject(dc, oldPen);
        DeleteObject(pathPen);

        HBRUSH dotBrush = CreateSolidBrush(C_GOLD);
        HGDIOBJ oldBrush = SelectObject(dc, dotBrush);
        HGDIOBJ oldDotPen = SelectObject(dc, GetStockObject(NULL_PEN));
        const int radius = std::max(2, cellSize / 9);
        for (int vertex : g_path) {
            const int r = vertex / cols;
            const int c = vertex % cols;
            const int cx = originX + c * cellSize + cellSize / 2;
            const int cy = originY + r * cellSize + cellSize / 2;
            Ellipse(dc, cx - radius, cy - radius, cx + radius, cy + radius);
        }
        SelectObject(dc, oldDotPen);
        SelectObject(dc, oldBrush);
        DeleteObject(dotBrush);
    }

    // Каждая внутренняя стена рисуется один раз.
    HPEN wallPen = CreatePen(PS_SOLID, std::max(2, cellSize / 12), C_WALL);
    HGDIOBJ oldWallPen = SelectObject(dc, wallPen);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int x = originX + c * cellSize;
            const int y = originY + r * cellSize;
            if (visible.hasWall(r, c, UP)) {
                MoveToEx(dc, x, y, nullptr);
                LineTo(dc, x + cellSize, y);
            }
            if (visible.hasWall(r, c, LEFT)) {
                MoveToEx(dc, x, y, nullptr);
                LineTo(dc, x, y + cellSize);
            }
            if (c == cols - 1 && visible.hasWall(r, c, RIGHT)) {
                MoveToEx(dc, x + cellSize, y, nullptr);
                LineTo(dc, x + cellSize, y + cellSize);
            }
            if (r == rows - 1 && visible.hasWall(r, c, DOWN)) {
                MoveToEx(dc, x, y + cellSize, nullptr);
                LineTo(dc, x + cellSize, y + cellSize);
            }
        }
    }
    SelectObject(dc, oldWallPen);
    DeleteObject(wallPen);

    int a=visible.start(), b=visible.goal();
    auto marker = [&](int v,const char* label,COLORREF color) {
        drawMarker(dc,originX+(v%cols)*cellSize+cellSize/2,
                   originY+(v/cols)*cellSize+cellSize/2,cellSize,label,color);
    };
    if (a!=b) marker(a,"S",C_GREEN);
    marker(b,a==b ? "=" : "E",C_RED);
}

void drawApplication(HDC dc, int width, int height) {
    RECT whole = makeRect(0, 0, width, height);
    fillRect(dc, whole, C_BG);
    const UiLayout layout = calculateLayout(width, height);

    // Верхняя панель.
    RECT eyebrow = makeRect(26, 17, 430, 38);
    drawText(dc, "АЛГОРИТМЫ  /  ВИЗУАЛИЗАТОР", eyebrow, C_ACCENT, 3);
    RECT title = makeRect(24, 39, 600, 82);
    drawText(dc, "Maze Studio", title, C_TEXT, 2);
    RECT subtitle = makeRect(250, 47, 760, 76);
    drawText(dc, "Создавай лабиринты. Сравнивай поиск пути.", subtitle, C_MUTED, 0);

    RECT statusPill = makeRect(width - 192, 38, width - 25, 72);
    roundedRect(dc, statusPill, 15, RGB(21, 52, 52), RGB(42, 105, 91), 1);
    RECT statusDot = makeRect(statusPill.left + 13, statusPill.top + 12,
                              statusPill.left + 23, statusPill.top + 22);
    HBRUSH dot = CreateSolidBrush(C_GREEN);
    HGDIOBJ oldDotBrush = SelectObject(dc, dot);
    HGDIOBJ oldDotPen = SelectObject(dc, GetStockObject(NULL_PEN));
    Ellipse(dc, statusDot.left, statusDot.top, statusDot.right, statusDot.bottom);
    SelectObject(dc, oldDotPen);
    SelectObject(dc, oldDotBrush);
    DeleteObject(dot);
    drawText(dc, "ГОТОВО К РАБОТЕ",
             makeRect(statusPill.left + 31, statusPill.top + 2, statusPill.right - 8, statusPill.bottom - 2),
             C_GREEN, 3);

    // Левая панель настроек.
    roundedRect(dc, layout.sidebar, 18, C_PANEL, RGB(36, 52, 77), 1);
    drawText(dc, "ПАРАМЕТРЫ", makeRect(layout.sidebar.left + 20, layout.sidebar.top + 18,
             layout.sidebar.right - 20, layout.sidebar.top + 43), C_TEXT, 1);
    drawText(dc, "Настрой размеры и алгоритмы", makeRect(layout.sidebar.left + 20,
             layout.sidebar.top + 45, layout.sidebar.right - 20, layout.sidebar.top + 66), C_MUTED, 3);

    drawText(dc, "РАЗМЕР СЕТКИ", makeRect(layout.sidebar.left + 20, layout.sidebar.top + 82,
             layout.sidebar.right - 20, layout.sidebar.top + 104), C_ACCENT, 3);
    const int innerLeft = layout.sidebar.left + 20;
    const int innerRight = layout.sidebar.right - 20;
    const int gap = 10;
    const int cardWidth = (innerRight - innerLeft - gap) / 2;
    const int cardTop = layout.sidebar.top + 112;
    RECT rowsCard = makeRect(innerLeft, cardTop, innerLeft + cardWidth, cardTop + 68);
    RECT colsCard = makeRect(innerLeft + cardWidth + gap, cardTop,
                             innerRight, cardTop + 68);
    drawSizeCard(dc, rowsCard, "СТРОКИ", g_rows, BTN_ROWS_MINUS, BTN_ROWS_PLUS,
                 layout.rowsMinus, layout.rowsPlus);
    drawSizeCard(dc, colsCard, "СТОЛБЦЫ", g_cols, BTN_COLS_MINUS, BTN_COLS_PLUS,
                 layout.colsMinus, layout.colsPlus);

    drawText(dc, "ГЕНЕРАЦИЯ", makeRect(innerLeft, layout.sidebar.top + 190,
             innerRight, layout.sidebar.top + 212), C_ACCENT, 3);
    drawButton(dc, BTN_GEN_DFS, layout.genDfs, "DFS", g_generationMethod == 0);
    drawButton(dc, BTN_GEN_KRUSKAL, layout.genKruskal, "Краскал", g_generationMethod == 1);
    drawButton(dc, BTN_GENERATE, layout.generate, "✦   СОЗДАТЬ ЛАБИРИНТ", false, true, 1);

    drawText(dc, "ПОИСК ПУТИ", makeRect(innerLeft, layout.sidebar.top + 366,
             innerRight, layout.sidebar.top + 390), C_ACCENT, 3);
    drawButton(dc, BTN_SEARCH_BFS, layout.searchBfs, "BFS", g_searchMethod == 0);
    drawButton(dc, BTN_SEARCH_ASTAR, layout.searchAStar, "A*", g_searchMethod == 1);
    drawButton(dc, BTN_SOLVE, layout.solve, "⌁   НАЙТИ КРАТЧАЙШИЙ ПУТЬ", false, true, 1);
    drawButton(dc, BTN_CLEAR_PATH, layout.clearPath, "Сбросить маршрут", false, false, 3);

    // Правая панель визуализации.
    roundedRect(dc, layout.canvas, 18, C_PANEL, RGB(36, 52, 77), 1);
    drawText(dc, "ВИЗУАЛИЗАЦИЯ", makeRect(layout.canvas.left + 22, layout.canvas.top + 18,
             layout.canvas.right - 220, layout.canvas.top + 43), C_TEXT, 1);
    drawText(dc, "Щёлкните клетку для настройки. BFS — минимум шагов, A* — минимум затрат.",
             makeRect(layout.canvas.left + 22, layout.canvas.top + 45,
                      layout.canvas.right - 20, layout.canvas.top + 65), C_MUTED, 3);

    RECT sizePill = makeRect(layout.canvas.right - 136, layout.canvas.top + 23,
                             layout.canvas.right - 20, layout.canvas.top + 53);
    roundedRect(dc, sizePill, 12, C_SURFACE, C_SURFACE_HI, 1);
    std::string sizeText = g_maze ? std::to_string(g_maze->rows()) + " × " +
                                   std::to_string(g_maze->cols()) : "— × —";
    drawText(dc, sizeText, sizePill, C_ACCENT, 1, DT_CENTER | DT_VCENTER | DT_SINGLELINE);

    const int statsTop = layout.canvas.top + 78;
    const int statsLeft = layout.canvas.left + 20;
    const int statsRight = layout.canvas.right - 20;
    const int statGap = 10;
    const int statWidth = (statsRight - statsLeft - 3 * statGap) / 4;
    std::string generatorName = g_maze ? (g_lastGenerationMethod == 0 ? "DFS" : "Краскал") : "—";
    std::string generationValue = g_maze ? milliseconds(g_generationMs) : "—";
    if (g_lastGenerationMethod<0) { generatorName="Файл"; generationValue="—"; }
    std::string pathValue = g_hasSearch && g_lastSearch.found ?
                            std::to_string(g_lastSearch.distance) : "—";
    std::string exploredValue = g_hasSearch ? std::to_string(g_lastSearch.expanded) : "—";
    if (searching) { pathValue="—"; exploredValue=std::to_string(cursorStep); }
    for (int i = 0; i < 4; ++i) {
        const int left = statsLeft + i * (statWidth + statGap);
        RECT card = makeRect(left, statsTop, left + statWidth, statsTop + 62);
        if (i == 0) drawStatCard(dc, card, "ГЕНЕРАТОР", generatorName, C_ACCENT);
        if (i == 1) drawStatCard(dc, card, "ВРЕМЯ СОЗДАНИЯ", generationValue, C_GREEN);
        if (i == 2) drawStatCard(dc, card, "ДЛИНА ПУТИ", pathValue, C_GOLD);
        if (i == 3) drawStatCard(dc, card, "ОБРАБОТАНО", exploredValue, C_RED);
    }

    RECT mazeArea = makeRect(layout.canvas.left + 20, layout.canvas.top + 155,
                             layout.canvas.right - 20, layout.canvas.bottom - 66);
    drawMaze(dc, mazeArea);

    // Подпись состояния и цветовая легенда.
    std::string status=g_status;
    if (playing()) status=std::string(paused ? "Пауза" : (frame ? "Генерация" : "Поиск"))+
        " • шаг "+std::to_string(cursorStep)+" из "+
        std::to_string(frame ? g_maze->openings().size() : g_lastSearch.order.size());
    drawText(dc, status, makeRect(layout.canvas.left + 24, layout.canvas.bottom - 53,
             layout.canvas.right - 24, layout.canvas.bottom - 34), C_MUTED, 3);
    const int legendY = layout.canvas.bottom - 22;
    drawText(dc, "S  старт", makeRect(layout.canvas.left + 24, legendY,
             layout.canvas.left + 100, legendY + 17), C_GREEN, 3);
    drawText(dc, "E  финиш", makeRect(layout.canvas.left + 110, legendY,
             layout.canvas.left + 195, legendY + 17), C_RED, 3);
    drawText(dc, "Золотая линия — найденный маршрут",
             makeRect(layout.canvas.left + 205, legendY,
                      layout.canvas.right - 20, legendY + 17), C_GOLD, 3);
}

void createMaze() {
    pitch=0;
    finishPlayback();
    g_maze = std::make_unique<Maze>(g_rows, g_cols);
    g_lastGenerationMethod = g_generationMethod;
    const auto started = std::chrono::steady_clock::now();
    if (g_generationMethod == 0) g_maze->generateDepthFirst();
    else g_maze->generateKruskal();
    const auto finished = std::chrono::steady_clock::now();
    g_generationMs = std::chrono::duration<double, std::milli>(finished - started).count();
    g_path.clear();
    g_hasSearch = false;
    g_lastSearch = SearchResult{};
    beginPlayback(false);
    g_status = "Лабиринт создан. Теперь можно найти кратчайший путь.";
}

void solveMaze() {
    if (!g_maze) {
        g_status = "Сначала создайте лабиринт — затем запустите поиск.";
        return;
    }
    finishPlayback();
    g_lastSearch = (g_searchMethod == 0) ? g_maze->solveBFS() : g_maze->solveAStar();
    g_path = g_lastSearch.path;
    g_hasSearch = true;
    beginPlayback(true);
    const std::string algorithm = (g_searchMethod == 0) ? "BFS" : "A*";
    if (g_lastSearch.found) {
        g_status = algorithm + ": шагов — " + std::to_string(g_lastSearch.distance) +
                   ", стоимость " + std::to_string(g_lastSearch.cost) + ", время " + milliseconds(g_lastSearch.elapsedMs) + ".";
    } else {
        g_status = algorithm + ": путь не найден.";
    }
}

void handleButton(ButtonId id) {
    switch (id) {
        case BTN_ROWS_MINUS: g_rows = std::max(MIN_MAZE_SIZE, g_rows - 1); break;
        case BTN_ROWS_PLUS:  g_rows = std::min(MAX_MAZE_SIZE, g_rows + 1); break;
        case BTN_COLS_MINUS: g_cols = std::max(MIN_MAZE_SIZE, g_cols - 1); break;
        case BTN_COLS_PLUS:  g_cols = std::min(MAX_MAZE_SIZE, g_cols + 1); break;
        case BTN_GEN_DFS: g_generationMethod = 0; break;
        case BTN_GEN_KRUSKAL: g_generationMethod = 1; break;
        case BTN_GENERATE: createMaze(); break;
        case BTN_SEARCH_BFS: g_searchMethod = 0; break;
        case BTN_SEARCH_ASTAR: g_searchMethod = 1; break;
        case BTN_SOLVE: solveMaze(); break;
        case BTN_CLEAR_PATH:
            finishPlayback();
            g_path.clear();
            g_hasSearch = false;
            g_lastSearch = SearchResult{};
            g_status = g_maze ? "Маршрут очищен. Лабиринт готов к новому поиску." :
                                "Сначала создайте лабиринт.";
            break;
        default: break;
    }
    InvalidateRect(g_window, nullptr, FALSE);
}

void fileAction(bool save) {
    if (save && !g_maze) { g_status="Сначала создайте лабиринт."; return; }
    wchar_t path[32768]{};
    OPENFILENAMEW dialog{};
    dialog.lStructSize=sizeof(dialog);
    dialog.hwndOwner=g_window;
    dialog.lpstrFilter=L"Лабиринт (*.maze)\0*.maze\0Все файлы\0*.*\0";
    dialog.lpstrFile=path;
    dialog.nMaxFile=32768;
    dialog.lpstrDefExt=L"maze";
    dialog.Flags=OFN_NOCHANGEDIR|OFN_PATHMUSTEXIST|(save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
    if (!(save ? GetSaveFileNameW(&dialog) : GetOpenFileNameW(&dialog))) return;
    try {
        if (save) {
            g_maze->save(std::filesystem::path(path));
            g_status="Лабиринт сохранён.";
        } else {
            auto loaded=std::make_unique<Maze>(Maze::load(std::filesystem::path(path)));
            handleButton(BTN_CLEAR_PATH);
            g_maze=std::move(loaded);
            g_rows=g_maze->rows();
            g_cols=g_maze->cols();
            g_lastGenerationMethod=-1;
            pitch=0;
            g_status="Лабиринт загружен.";
        }
    } catch (const std::exception& e) { g_status=e.what(); }
}

void editCell(POINT pt) {
    if (!g_maze || playing() || !pitch || pt.x<gridX || pt.y<gridY) return;
    int x=(pt.x-gridX)/pitch, y=(pt.y-gridY)/pitch, cols=g_maze->cols();
    if (x>=cols || y>=g_maze->rows()) return;
    int v=y*cols+x;
    HMENU menu=CreatePopupMenu(), weights=CreatePopupMenu();
    AppendMenuW(menu,MF_STRING,1,L"Назначить старт");
    AppendMenuW(menu,MF_STRING,2,L"Назначить финиш");
    for (int i=1;i<=9;++i) AppendMenuW(weights,i==g_maze->weight(v)?MF_CHECKED:0,
                                      10+i,std::to_wstring(i).c_str());
    AppendMenuW(menu,MF_POPUP,reinterpret_cast<UINT_PTR>(weights),L"Стоимость входа");
    const wchar_t* labels[]={L"Открыть вверх",L"Открыть вправо",L"Открыть вниз",L"Открыть влево"};
    for (int d=0;d<4;++d) {
        int nx=x+DC[d],ny=y+DR[d];
        if (nx>=0 && nx<cols && ny>=0 && ny<g_maze->rows() && g_maze->hasWall(y,x,d))
            AppendMenuW(menu,MF_STRING,20+d,labels[d]);
    }
    ClientToScreen(g_window,&pt);
    int action=TrackPopupMenu(menu,TPM_RETURNCMD,pt.x,pt.y,0,g_window,nullptr);
    DestroyMenu(menu);
    if (!action) return;
    handleButton(BTN_CLEAR_PATH);
    if (action==1) g_maze->endpoints(v,g_maze->goal());
    else if (action==2) g_maze->endpoints(g_maze->start(),v);
    else if (action>=20) g_maze->openPassage(v,action-20);
    else g_maze->setWeight(v,action-10);
    g_status="Клетка ("+std::to_string(y)+", "+std::to_string(x)+"), стоимость входа "+
        std::to_string(g_maze->weight(v))+".";
}

void createFonts() {
    g_fonts[0] = CreateFontW(-16, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
                             DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    g_fonts[1] = CreateFontW(-17, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
                             DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    g_fonts[2] = CreateFontW(-27, 0, 0, 0, FW_BOLD, FALSE, FALSE, FALSE,
                             DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    g_fonts[3] = CreateFontW(-12, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
                             DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                             CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
}

LRESULT CALLBACK windowProcedure(HWND window, UINT message, WPARAM wParam, LPARAM lParam) {
    switch (message) {
        case WM_CREATE:
            g_window = window;
            createFonts();
            {
                HMENU menu=CreateMenu();
                AppendMenuW(menu,0,LoadFile,L"Открыть…");
                AppendMenuW(menu,0,SaveFile,L"Сохранить…");
                AppendMenuW(menu,0,Animate,L"Анимация");
                AppendMenuW(menu,0,Pause,L"Пауза / Продолжить");
                AppendMenuW(menu,0,Step,L"Шаг");
                AppendMenuW(menu,0,Finish,L"К результату");
                SetMenu(window,menu);
            }
            return 0;

        case WM_TIMER:
            if (wParam==1 && !paused && playing()) nextStep();
            return 0;
        case WM_COMMAND:
            switch (LOWORD(wParam)) {
                case SaveFile: fileAction(true); break;
                case LoadFile: fileAction(false); break;
                case Animate:
                    animated=!animated;
                    CheckMenuItem(GetMenu(window),Animate,animated?MF_CHECKED:MF_UNCHECKED);
                    DrawMenuBar(window);
                    if (!animated) finishPlayback();
                    g_status=animated ? "Анимация включена. Создайте лабиринт или запустите поиск." : "Анимация выключена.";
                    break;
                case Pause: if (playing()) paused=!paused; break;
                case Step: if (playing()) { paused=true; nextStep(); } break;
                case Finish: finishPlayback(); break;
            }
            InvalidateRect(window,nullptr,FALSE);
            return 0;
        case WM_GETMINMAXINFO: {
            auto* info = reinterpret_cast<MINMAXINFO*>(lParam);
            info->ptMinTrackSize.x = 1120;
            info->ptMinTrackSize.y = 790;
            return 0;
        }

        case WM_ERASEBKGND:
            return 1;

        case WM_MOUSEMOVE: {
            TRACKMOUSEEVENT tracking{};
            tracking.cbSize = sizeof(tracking);
            tracking.dwFlags = TME_LEAVE;
            tracking.hwndTrack = window;
            TrackMouseEvent(&tracking);
            RECT client{};
            GetClientRect(window, &client);
            const UiLayout layout = calculateLayout(rectWidth(client), rectHeight(client));
            const int newHover = hitTest(layout, POINT{GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam)});
            if (newHover != g_hoverButton) {
                g_hoverButton = newHover;
                InvalidateRect(window, nullptr, FALSE);
            }
            return 0;
        }

        case WM_MOUSELEAVE:
            g_hoverButton = BTN_NONE;
            InvalidateRect(window, nullptr, FALSE);
            return 0;

        case WM_LBUTTONUP: {
            RECT client{};
            GetClientRect(window, &client);
            const UiLayout layout = calculateLayout(rectWidth(client), rectHeight(client));
            const ButtonId id = static_cast<ButtonId>(hitTest(
                layout, POINT{GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam)}));
            if (id==BTN_NONE) editCell(POINT{GET_X_LPARAM(lParam),GET_Y_LPARAM(lParam)});
            else handleButton(id);
            return 0;
        }

        case WM_PAINT: {
            PAINTSTRUCT paint{};
            HDC target = BeginPaint(window, &paint);
            RECT client{};
            GetClientRect(window, &client);
            const int width = rectWidth(client);
            const int height = rectHeight(client);

            HDC buffer = CreateCompatibleDC(target);
            HBITMAP bitmap = CreateCompatibleBitmap(target, width, height);
            HGDIOBJ oldBitmap = SelectObject(buffer, bitmap);
            drawApplication(buffer, width, height);
            BitBlt(target, 0, 0, width, height, buffer, 0, 0, SRCCOPY);
            SelectObject(buffer, oldBitmap);
            DeleteObject(bitmap);
            DeleteDC(buffer);
            EndPaint(window, &paint);
            return 0;
        }

        case WM_DESTROY:
            for (HFONT font : g_fonts) {
                if (font) DeleteObject(font);
            }
            PostQuitMessage(0);
            return 0;
    }
    return DefWindowProcW(window, message, wParam, lParam);
}

} // namespace

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR args, int showCommand) {
    SetProcessDPIAware();

    const wchar_t CLASS_NAME[] = L"MazeStudioWindowClass";
    WNDCLASSEXW windowClass{};
    windowClass.cbSize = sizeof(windowClass);
    windowClass.style = CS_HREDRAW | CS_VREDRAW;
    windowClass.lpfnWndProc = windowProcedure;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    windowClass.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_WINDOW + 1);
    windowClass.lpszClassName = CLASS_NAME;

    if (!RegisterClassExW(&windowClass)) {
        MessageBoxW(nullptr, L"Не удалось зарегистрировать класс окна.",
                    L"Maze Studio", MB_ICONERROR | MB_OK);
        return 1;
    }

    HWND window = CreateWindowExW(
        0, CLASS_NAME, L"Maze Studio — Генератор лабиринтов",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, 1460, 960,
        nullptr, nullptr, instance, nullptr);

    if (!window) {
        MessageBoxW(nullptr, L"Не удалось создать окно приложения.",
                    L"Maze Studio", MB_ICONERROR | MB_OK);
        return 1;
    }

    if (std::wstring(args)==L"--self-test") {
        ShowWindow(window,SW_SHOWNOACTIVATE);
        SendMessageW(window,WM_COMMAND,Animate,0);
        handleButton(BTN_GENERATE);
        SendMessageW(window,WM_COMMAND,Step,0);
        UpdateWindow(window);
        bool ok=frame && cursorStep==1 && paused;
        SendMessageW(window,WM_COMMAND,Finish,0);
        handleButton(BTN_SOLVE);
        SendMessageW(window,WM_COMMAND,Step,0);
        UpdateWindow(window);
        ok=ok && searching && cursorStep==1 && visitedCells[0];
        SendMessageW(window,WM_COMMAND,Finish,0);
        UpdateWindow(window);
        ok=ok && !g_path.empty() && g_path.back()==g_maze->goal();
        handleButton(BTN_CLEAR_PATH);
        DestroyWindow(window);
        return ok && g_path.empty() ? 0 : 1;
    }
    ShowWindow(window, showCommand);
    UpdateWindow(window);

    MSG message{};
    while (GetMessageW(&message, nullptr, 0, 0) > 0) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return static_cast<int>(message.wParam);
}

#else // Консольная версия для Linux/macOS

int main() {
    std::setlocale(LC_ALL, "");
    g_useColor = enableColorOutput();

    std::unique_ptr<Maze> maze;
    std::vector<int> displayedPath;
    bool animate = false;
    bool pathWasCalculated = false;

    std::cout << "Генератор случайных лабиринтов и поиск кратчайшего пути\n"
              << "Поддерживаются генерация DFS / Краскал и поиск BFS / A*.\n";

    try {
        while (true) {
            printMenu();
            const int choice = readInt("Выберите пункт меню: ", 0, 10);

            if (choice == 0) {
                std::cout << "Программа завершена.\n";
                break;
            }

            if (choice >= 5) {
                try {
                    if (choice == 9) {
                        animate = !animate;
                        std::cout << (animate ? "Пошаговый режим включён\n" : "Пошаговый режим выключен\n");
                        continue;
                    }
                    if (!maze && choice!=6) {
                        std::cout << "Создайте или загрузите лабиринт.\n";
                        continue;
                    }
                    auto cell = [&]() {
                        int r = readInt("Строка: ",0,maze->rows()-1);
                        return r*maze->cols()+readInt("Столбец: ",0,maze->cols()-1);
                    };
                    if (choice<=6) {
                        std::string file;
                        std::cout << "Имя файла: ";
                        if (!std::getline(std::cin,file)) break;
                        if (choice==5) {
                            maze->save(file);
                            std::cout << "Сохранено.\n";
                            continue;
                        }
                        maze=std::make_unique<Maze>(Maze::load(file));
                    } else if (choice==7) {
                        std::cout << "Старт\n";
                        int a=cell();
                        std::cout << "Финиш\n";
                        maze->endpoints(a,cell());
                    } else {
                        int v=cell();
                        if (choice==8) maze->setWeight(v,readInt("Вес (1–9): ",1,9));
                        else maze->openPassage(v,readInt("0 вверх, 1 вправо, 2 вниз, 3 влево: ",0,3));
                    }
                    displayedPath.clear();
                    pathWasCalculated=false;
                    maze->print();
                } catch (const std::exception& e) { std::cout << e.what() << '\n'; }
                continue;
            }
            auto advance = [] {
                std::cout << "Enter — шаг, q — завершить показ: ";
                std::string line;
                return std::getline(std::cin,line) && line!="q";
            };
            if (choice == 1) {
                const int rows = readInt("Количество строк (2-40): ", 2, 40);
                const int cols = readInt("Количество столбцов (2-40): ", 2, 40);

                std::cout << "\nСпособ генерации:\n"
                          << "1. Depth-First Search (DFS)\n"
                          << "2. Алгоритм Краскала\n";
                const int generationChoice = readInt("Ваш выбор: ", 1, 2);

                maze = std::make_unique<Maze>(rows, cols);
                const auto started = std::chrono::steady_clock::now();
                if (generationChoice == 1) {
                    maze->generateDepthFirst();
                } else {
                    maze->generateKruskal();
                }
                const auto finished = std::chrono::steady_clock::now();
                const double elapsed = std::chrono::duration<double, std::milli>(finished - started).count();

                if (animate) {
                    Maze frame(rows,cols);
                    for (auto [v,d]: maze->openings()) {
                        frame.openPassage(v,d);
                        frame.print();
                        if (!advance()) break;
                    }
                }
                displayedPath.clear();
                pathWasCalculated = false;

                std::cout << "\nЛабиринт " << rows << " x " << cols << " создан методом "
                          << (generationChoice == 1 ? "DFS" : "Краскала")
                          << ". Время генерации: " << std::fixed << std::setprecision(3)
                          << elapsed << " мс\n";
                maze->print();
            } else if (choice == 2) {
                if (!maze) {
                    std::cout << "Сначала создайте лабиринт (пункт 1).\n";
                    continue;
                }

                std::cout << "\nСпособ поиска:\n"
                          << "1. BFS (поиск в ширину)\n"
                          << "2. A*\n";
                const int searchChoice = readInt("Ваш выбор: ", 1, 2);
                const SearchResult result = (searchChoice == 1) ? maze->solveBFS() : maze->solveAStar();
                if (animate) {
                    std::vector<int> seen;
                    for (int v: result.order) {
                        seen.push_back(v);
                        maze->print(seen);
                        std::cout << "* — обработанные клетки. ";
                        if (!advance()) break;
                    }
                }
                displayedPath = result.path;
                pathWasCalculated = true;

                printSearchResult(result, searchChoice == 1 ? "BFS" : "A*");
                maze->print(displayedPath);
            } else if (choice == 3) {
                if (!maze) {
                    std::cout << "Лабиринт ещё не создан. Выберите пункт 1.\n";
                } else {
                    maze->print(pathWasCalculated ? displayedPath : std::vector<int>{});
                }
            } else if (choice == 4) {
                printHelp();
            }
        }
    } catch (const std::exception& error) {
        std::cout << "\nЗавершение программы: " << error.what() << '\n';
    }

    return 0;
}

#endif // _WIN32

#endif // MAZE_TEST
