#pragma once
#include "baselines/common.hpp"
#include <vector>

namespace baseline {
const bool DEBUG_SEQSIPP = false;

struct SEQSIPP {
  SIPP solver;
	vector<STState> plan;

	inline SEQSIPP(GRID* g, CSTR& cstrs): solver(g, cstrs) { };

  inline Cost run(VID vo, const vector<VID> &targets, DistTable* alldist=nullptr) {
		VID cur = vo;
		Time curt = 0;
		plan.clear();
		for (int i=0; i<targets.size(); i++) {
			curt = solver.run(cur, targets[i], curt, alldist);	
			if (curt < 0) {
				break;
			}
			curt += SIPP::service_time;
			cur = targets[i];

			auto path = solver.get_path_fromPtr();
			assert (solver.validate(path));
			if (DEBUG_SEQSIPP) {
				cout << "Path to " << i <<"-th target: " << targets[i] << endl;
				for (auto v: path) {
					auto x = solver.graph->x(v.v);
					auto y = solver.graph->y(v.v);
					cout << "\t(" << x << "," << y << ")-" << v.v << ", " << v.t << endl;;
				}
				cout << endl;
			}
			for (auto v: path) {
				plan.push_back({v.v, v.t, i});			
			}
			plan.back().t += SIPP::service_time;
		}
		return curt;
	}

	inline vector<STState> get_path_fromPtr() { return plan; }
	inline bool validate(vector<STState>& path) {
		int l=0, r=0;
		while (l < path.size()) {
			vector<raplab::search::STState> subpath = {};
			while (r < path.size() && path[r].i == path[l].i) {
				subpath.push_back({path[r].v, path[r].t});
				r++;
			}
			if (!solver.validate(subpath)) return false;
			l = r;
		}
		return true;
	}
};

} // namespace compare
