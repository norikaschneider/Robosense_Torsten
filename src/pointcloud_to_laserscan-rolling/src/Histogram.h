/*
 * Histogram.h
 *
 *  Created on: 02.06.2026
 *      Author: Torst
 */

#ifndef HISTOGRAM_H_
#define HISTOGRAM_H_

#include <vector>

using namespace std;

class Histogram {
	vector<int> counts;
	float bin_width;
	float min_edge;
	float max_edge;
public:
	Histogram(float bin_width, float min_edge, float max_edge);
	virtual ~Histogram();

	void add(float value);
	float get_edge(int bin);
	int get_bin(float value);
	int get_N(int bin);
	int get_bin_index_of_maximum();
	float get_mean(int middle, int around);
	int get_N_mean(int middle, int around);

	float getBinWidth();

	const vector<int>& getCounts() const {
		return counts;
	}

	float getMinEdge() const {
		return min_edge;
	}

	float getMaxEdge() const {
		return max_edge;
	}
};

#endif /* HISTOGRAM_H_ */
