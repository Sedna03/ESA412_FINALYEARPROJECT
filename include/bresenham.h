#pragma once

typedef void (*BresenhamVisitFn)(int x, int y, void *userData);

void bresenham_line(int x0, int y0, int x1, int y1, BresenhamVisitFn visit, void *userData);