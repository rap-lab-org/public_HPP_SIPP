#pragma once
#include <algorithm>
#include <bitset>
#include <cstdlib>
#include <string>
#include <vector>
#include <sstream>

namespace raplab {

namespace search {

class TaskVec {
public:
  std::vector<bool> data;
  TaskVec(){};
  TaskVec(int n) : data(std::vector<bool>(n, false)){};
  TaskVec(const TaskVec &other) : data(other.data){};

  inline int size() const { return data.size(); }
  inline bool get(int idx) const { return data.at(idx); }

  inline void set(int idx, bool v) { data[idx] = v; };

  inline bool is_subset(const TaskVec &other) const {
    // check if `this` is subset of `other`
    for (int i = 0; i < data.size(); i++) {
      if (data.at(i) && (!other.get(i)))
        return false;
    }
    return true;
  }

  inline bool is_all(bool v) const {
    for (const auto &i : data)
      if (i != v)
        return false;
    return true;
  }

  inline void all_exisits(std::vector<int>& idx) const {
  	idx.clear();
  	for (int i=0; i<data.size(); i++) if (data.at(i) == true) {
  		idx.push_back(i);
  	}
  }

	inline void all_notexists(std::vector<int>& idx) const {
		idx.clear();
  	for (int i=0; i<data.size(); i++) if (data.at(i) == false) {
  		idx.push_back(i);
  	}
	}

  std::string to_str() const {
		std::string res = "|";
		for (int i=0; i<data.size(); i++) res += std::to_string(data[i]);
		res += "|";
		std::reverse(res.begin(), res.end());
		return res;
	}
};

class TaskSet {
	typedef unsigned long long ull;
public:
  // support max 256 bits
  // data[0]: 0 - 63
  // data[1]: 64 - 127
  // data[2]: 128 - 191
  // data[3]: 192 - 255
	static const ull B = 6;
	static const ull N = 1<<B;
  std::bitset<N> data[4];
  inline TaskSet() { _size = -1; };
  inline TaskSet(int n) { // init n bits to represent todo tasks
    // cannot larger than 256
    if (n > 4ull*N)
      exit(1);
    _size = n;

    // 1. all tasks are marked as done
    data[0].set();
    data[1].set();
    data[2].set();
    data[3].set();

    // 2. mark [0, n) tasks as todo (false)
    int bid = 0;
    while (n > 0) {
      if (n > N) {
				// set all bits to 0
        data[bid].reset();
        n -= N;
        bid++;
      } else {
				// set [0, n) bits to 0
        data[bid] ^= ((ull)1 << (ull)n) - (ull)1;
        break;
      }
    }
  };

  inline TaskSet(const TaskSet &other) {
    data[0] = other.data[0];
    data[1] = other.data[1];
    data[2] = other.data[2];
    data[3] = other.data[3];
    _size = other.size();
  };

  inline bool is_subset(const TaskSet &other) const {
    return _is_subset(0, other.data[0]) && _is_subset(1, other.data[1]) &&
           _is_subset(2, other.data[2]) && _is_subset(3, other.data[3]);
  }

	inline bool is_all_false() const {
      int n = _size;
      int bid = 0;
      while (n > 0) {
        if (n > N) {
          // [bid*N, (bid+1)*N) bits must be 0
          if (data[bid].any())
            return false;
          n -= N;
          bid++;
        } else {
          // [bid*N..n) bits must be 0
          if ((~data[bid]) != (((ull)1 << (ull)n) - (ull)1))
            return false;
        }
      }
			return true;
	}

  inline bool is_all_true() const {
    // for (int i=0; i<_size; i++) if (get(i) != v) return false;
    // return true;
		return data[0].all() && data[1].all() && data[2].all() && data[3].all();
  }

  inline int size() const { return _size; }

  inline void set(int pos, bool v) {
    auto bid = pos >> B;
    auto idx = pos & (N - 1);
    // auto bid = pos / N;
    // auto idx = pos % N;
    data[bid][idx] = v;
  };

  inline bool get(int pos) const {
    auto bid = pos >> B;
    auto idx = pos & (N - 1);
    // auto bid = pos / N;
    // auto idx = pos % N;
    return data[bid][idx];
  }

  std::string to_str() const {
    std::string res = "|";
		for (int i=0; i<_size; i++) res += std::to_string(get(i));
		res += "|";
		std::reverse(res.begin(), res.end());
    return res;
  }

  inline bool _is_subset(int bid, const std::bitset<N> &other) const {
    // `this` is subset of `other`
    return (other & data[bid]) == data[bid];
  }

  inline void all_exisits(std::vector<int>& idx) const {
  	idx.clear();
  	for (int i=0; i<_size; i++) if (get(i) == true) {
  		idx.push_back(i);
  	}
  }

	inline void all_notexists(std::vector<int>& idx) const {
		idx.clear();
  	for (int i=0; i<_size; i++) if (get(i) == false) {
  		idx.push_back(i);
  	}
	}

	inline bool operator==(const TaskSet& rhs) const {
		return data[0] == rhs.data[0] && 
					 data[1] == rhs.data[1] && 
					 data[2] == rhs.data[2] && 
					 data[3] == rhs.data[3];
	}

	inline bool operator!=(const TaskSet& rhs) const {
		return !(this->operator==(rhs));
	}

	std::string str() const {
		std::stringstream ss;
		ss << "{";
		for (int i=0; i<_size; i++) 
		{
			if (get(i)) 
				ss << i << ",";
		}
		ss << "}";
		return ss.str();
	}

private:
  int _size;
};

} // namespace search
} // namespace rzq
