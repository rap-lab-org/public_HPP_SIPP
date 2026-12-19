#pragma once

namespace lkh {
static int *ReadableTour = 0;
static int ReadableTourSize = 0;
static int ReadableTourAllocated = 100;

void ReadableTourPut(int x);

void ReadableTourClear();
void TheTour(int *Tour, long long Cost);


long long ElkaiSolveProblem(char *params, char *problem, int *tourSize,
                           int **tourPtr);
}
