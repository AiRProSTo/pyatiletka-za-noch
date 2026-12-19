#define MAZE_TEST
#include "../main.cpp"

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

int countOpenEdges(const Maze& maze) {
    int edges = 0;
    for (int r = 0; r < maze.rows(); ++r) {
        for (int c = 0; c < maze.cols(); ++c) {
            if (c + 1 < maze.cols() && !maze.hasWall(r, c, RIGHT)) {
                ++edges;
            }
            if (r + 1 < maze.rows() && !maze.hasWall(r, c, DOWN)) {
                ++edges;
            }
        }
    }
    return edges;
}

void checkWallSymmetryAndBounds(const Maze& maze) {
    for (int r = 0; r < maze.rows(); ++r) {
        for (int c = 0; c < maze.cols(); ++c) {
            for (int dir = 0; dir < 4; ++dir) {
                const int nr = r + DR[dir];
                const int nc = c + DC[dir];
                const bool open = !maze.hasWall(r, c, dir);
                if (nr < 0 || nr >= maze.rows() || nc < 0 || nc >= maze.cols()) {
                    require(!open, "A passage must not lead outside the grid.");
                } else {
                    require(maze.hasWall(nr, nc, OPPOSITE[dir]) == !open,
                            "Neighbouring cells must agree about their shared wall.");
                }
            }
        }
    }
}

void checkConnected(const Maze& maze) {
    const int total = maze.rows() * maze.cols();
    std::vector<bool> visited(static_cast<std::size_t>(total), false);
    std::queue<int> queue;
    queue.push(0);
    visited[0] = true;
    int reached = 0;

    while (!queue.empty()) {
        const int v = queue.front();
        queue.pop();
        ++reached;
        const int r = v / maze.cols();
        const int c = v % maze.cols();
        for (int dir = 0; dir < 4; ++dir) {
            if (maze.hasWall(r, c, dir)) {
                continue;
            }
            const int nr = r + DR[dir];
            const int nc = c + DC[dir];
            if (nr < 0 || nr >= maze.rows() || nc < 0 || nc >= maze.cols()) {
                continue;
            }
            const int next = nr * maze.cols() + nc;
            if (!visited[static_cast<std::size_t>(next)]) {
                visited[static_cast<std::size_t>(next)] = true;
                queue.push(next);
            }
        }
    }
    require(reached == total, "Every cell must be reachable from the start.");
}

void checkPath(const Maze& maze, const SearchResult& result, const std::string& label) {
    const int goal = maze.rows() * maze.cols() - 1;
    require(result.found, label + " must find a path in a generated perfect maze.");
    require(!result.path.empty(), label + " path must not be empty.");
    require(result.path.front() == 0, label + " path must start at cell 0.");
    require(result.path.back() == goal, label + " path must end at the last cell.");
    require(result.distance == static_cast<int>(result.path.size()) - 1,
            label + " distance must equal the number of edges in the path.");

    for (std::size_t i = 1; i < result.path.size(); ++i) {
        const int prev = result.path[i - 1];
        const int next = result.path[i];
        const int r1 = prev / maze.cols();
        const int c1 = prev % maze.cols();
        const int r2 = next / maze.cols();
        const int c2 = next % maze.cols();
        require(std::abs(r1 - r2) + std::abs(c1 - c2) == 1,
                label + " path must move only to an adjacent cell.");
        int dir = -1;
        if (r2 == r1 - 1) dir = UP;
        else if (c2 == c1 + 1) dir = RIGHT;
        else if (r2 == r1 + 1) dir = DOWN;
        else if (c2 == c1 - 1) dir = LEFT;
        require(dir >= 0 && maze.hasWall(r1, c1, dir) == false,
                label + " path must follow an open passage.");
    }
}

void checkInvalidDimensions() {
    bool lowRejected = false;
    bool highRejected = false;
    try { Maze invalid(1, 5); } catch (const std::invalid_argument&) { lowRejected = true; }
    try { Maze invalid(5, 41); } catch (const std::invalid_argument&) { highRejected = true; }
    require(lowRejected, "Maze must reject dimensions below 2.");
    require(highRejected, "Maze must reject dimensions above 40.");
}

void runGeneratorCase(int rows, int cols, bool useKruskal) {
    Maze maze(rows, cols);
    if (useKruskal) {
        maze.generateKruskal();
    } else {
        maze.generateDepthFirst();
    }

    checkWallSymmetryAndBounds(maze);
    checkConnected(maze);
    require(countOpenEdges(maze) == rows * cols - 1,
            "A generated perfect maze must contain exactly V-1 open passages.");

    const SearchResult bfs = maze.solveBFS();
    const SearchResult astar = maze.solveAStar();
    checkPath(maze, bfs, "BFS");
    checkPath(maze, astar, "A*");
    require(bfs.distance == astar.distance,
            "BFS and A* must return shortest paths of equal length.");
    require(bfs.expanded <= static_cast<std::size_t>(rows * cols),
            "BFS expanded-cell count must not exceed the number of cells.");
    require(astar.expanded <= static_cast<std::size_t>(rows * cols),
            "A* expanded-cell count must not exceed the number of cells.");
}

} // namespace

int main() {
    checkInvalidDimensions();
    Maze m(2,3);
    for (int v: {0,1,3,4}) m.openPassage(v,RIGHT);
    m.openPassage(0,DOWN);
    m.openPassage(2,DOWN);
    m.endpoints(2,0);
    m.setWeight(1,9);
    m.setWeight(2,8);
    auto bfs=m.solveBFS(), astar=m.solveAStar();
    require(bfs.distance==2 && bfs.cost==10,"BFS step optimum");
    require(astar.distance==4 && astar.cost==4,"A* cost optimum");
    require(astar.order.front()==2 && astar.order.back()==0,"search frames");
    auto file=std::filesystem::temp_directory_path() /
        ("maze-test-"+std::to_string(std::random_device{}())+".maze");
    m.save(file);
    auto copy=Maze::load(file);
    require(copy.solveAStar().path==astar.path && copy.solveBFS().cost==10 &&
            copy.weight(2)==8,"file round trip");
    for (auto data: {"MAZE1 2 2 0 3 15 1", "MAZE1 2 2 0 3 13 1 15 1 15 1 15 1",
                    "MAZE1 2 2 0 3 15 1 15 0 15 1 15 1","MAZE1 2 2 0 5","bad"}) {
        std::ofstream(file) << data;
        bool rejected=false;
        try { Maze::load(file); } catch (const std::exception&) { rejected=true; }
        require(rejected,"invalid maze accepted");
    }
    std::filesystem::remove(file);
    m.endpoints(1,1);
    require(m.solveAStar().cost==0 && m.solveBFS().distance==0,"same cell");
    for (bool dfs: {true,false}) {
        Maze original(12,9), replay(12,9);
        if (dfs) original.generateDepthFirst(); else original.generateKruskal();
        for (auto [v,d]: original.openings()) replay.openPassage(v,d);
        require(original.openings().size()==107 &&
                replay.solveBFS().path==original.solveBFS().path,"generation frames");
    }
    std::cout << "PASS: weights, endpoints, files and playback.\n";

    int cases = 0;
    for (int rows = 2; rows <= 40; ++rows) {
        for (int cols = 2; cols <= 40; ++cols) {
            runGeneratorCase(rows, cols, false);
            runGeneratorCase(rows, cols, true);
            cases += 2;
        }
    }

    std::cout << "PASS: " << cases
              << " generator/size cases; BFS and A* shortest-path checks passed.\n";
    std::cout << "PASS: connectivity, V-1 passages, wall symmetry, path validity, "
                 "and dimension validation.\n";
    return EXIT_SUCCESS;
}
