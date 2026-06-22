#include "bresenham.h"

void bresenham_line(int x0, int y0, int x1, int y1, BresenhamVisitFn visit, void *userData) {
	if (visit == nullptr) {
		return;
	}

	const int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
	const int sx = (x0 < x1) ? 1 : -1;
	const int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
	const int sy = (y0 < y1) ? 1 : -1;
	int err = dx + dy;

	while (true) {
		visit(x0, y0, userData);
		if (x0 == x1 && y0 == y1) {
			break;
		}
		const int e2 = 2 * err;
		if (e2 >= dy) {
			err += dy;
			x0 += sx;
		}
		if (e2 <= dx) {
			err += dx;
			y0 += sy;
		}
	}
}