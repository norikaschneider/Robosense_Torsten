/*
 * Histogram.cpp
 *
 *  Created on: 02.06.2026
 *      Author: Torst
 */

#include "Histogram.h"
#include <iostream>
#include <cmath>

Histogram::Histogram(float bin_width, float min_edge, float max_edge)
:counts((((max_edge - min_edge) / bin_width) + 1), 0) {
	this->max_edge = max_edge;
	this->min_edge = min_edge;
	this->bin_width = bin_width;
}

Histogram::~Histogram() {
	// TODO Auto-generated destructor stub
}

void Histogram::add(float value) {
//	cout << value << ' ' << get_bin(value) << ';' << get_edge(get_bin(value)) << ';' << endl;
	int i = get_bin(value);
	if(i >= 0 && i < counts.size()) counts[i]++;
}

float Histogram::get_edge(int bin) {
	return bin*getBinWidth() + min_edge;
}

int Histogram::get_bin(float value) {
//	cout << value << ' ' << min_edge << ' ' << bin_width << ';' << floor((value - min_edge) / getBinWidth()) << endl;

	return floor( (value - min_edge) / getBinWidth());
}

int Histogram::get_N(int bin)
{
    return counts[bin];
}

int Histogram::get_bin_index_of_maximum()
{
	int bin_index_of_maximum = 0;

	for (size_t i = 1; i < counts.size(); i++)
	{
		if(counts[i] > counts[bin_index_of_maximum]) {
			bin_index_of_maximum = i;
		}
	}
    return bin_index_of_maximum;
}

float Histogram::get_mean(int middle, int around)
{
	float mean = 0;
	int sum = 0;
	
	for (int i = middle - around; i <= (middle + around); i++)
	{
		if(i >= 0 && i < counts.size()) {
			mean += get_N(i) * get_edge(i);
			sum += get_N(i);
		}
	}
	
	mean = mean / sum;
    return mean;
}

int Histogram::get_N_mean(int middle, int around)
{
    int sum = 0;
	
	for (int i = middle - around; i <= (middle + around); i++)
	{
		if(i >= 0 && i < counts.size()) {
			sum += get_N(i);
		}
	}
    return sum;
}

float Histogram::getBinWidth() {
	return bin_width;
}
