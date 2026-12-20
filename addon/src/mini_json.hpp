// Minimal JSON reader for config/impacts.json (objects, arrays, numbers, strings, true/false/null). Portable C++,
// no exceptions escape: parse() returns false on malformed input and the caller keeps the previous config.
#pragma once
#include <cctype>
#include <cstdlib>
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace mfx {

// settings read out of a config once and kept with it (CfgRef below; compile_cfg fills it): reading a struct of settings takes
// hundreds of lookups by name, and every effect did it several times a frame. Never copied or moved along: a copy is usually
// about to be changed. Whoever changes a config in place drops it (Json::changed) and compiles it again
struct Compiled {
	std::shared_ptr<const std::array<std::shared_ptr<const void>, 12>> v;
	Compiled() = default;
	Compiled(const Compiled&) {}
	Compiled(Compiled&& o) noexcept { o.v.reset(); }
	Compiled& operator=(const Compiled&) { v.reset(); return *this; }
	Compiled& operator=(Compiled&& o) noexcept { v.reset(); o.v.reset(); return *this; }
};

struct Json {
	enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
	double num = 0;
	bool b = false;
	std::string str;
	std::vector<Json> arr;
	std::map<std::string, Json, std::less<>> obj;
	Compiled compiled;
	void changed() { compiled.v.reset(); }

	const Json& operator[](std::string_view k) const
	{
		static const Json none;
		if (type != Obj) return none;
		auto it = obj.find(k);
		return it == obj.end() ? none : it->second;
	}
	const Json& operator[](size_t i) const
	{
		static const Json none;
		return (type == Arr && i < arr.size()) ? arr[i] : none;
	}
	template <size_t N> const Json& operator[](const char (&k)[N]) const { return (*this)[std::string_view(k, N - 1)]; }
	bool has(const std::string& k) const { return type == Obj && obj.count(k); }
	double d(double def = 0) const { return type == Num ? num : (type == Bool ? (b ? 1 : 0) : def); }
	// [a, b] range or a single number (range of zero width)
	double lo(double def = 0) const { return type == Arr && arr.size() >= 1 ? arr[0].d(def) : d(def); }
	double hi(double def = 0) const { return type == Arr && arr.size() >= 2 ? arr[1].d(def) : lo(def); }
};

// a struct of settings C (made from a whole config: C(const Json&), its place C::CFG_SLOT): the one kept with the config, else read now
template <class C>
class CfgRef {
	std::optional<C> own;
	const C* p;
public:
	explicit CfgRef(const Json& j)
	{
		p = j.compiled.v ? static_cast<const C*>((*j.compiled.v)[size_t(C::CFG_SLOT)].get()) : nullptr;
		if (!p) { own.emplace(j); p = &*own; }
	}
	CfgRef(const CfgRef&) = delete;
	CfgRef& operator=(const CfgRef&) = delete;
	const C& operator*() const { return *p; }
	const C* operator->() const { return p; }
};
template <class... C>
void compile_cfg(Json& j)
{
	j.changed();   // (what is made below reads j itself)
	auto a = std::make_shared<std::array<std::shared_ptr<const void>, 12>>();
	(void(((*a)[size_t(C::CFG_SLOT)] = std::make_shared<const C>(j))), ...);
	j.compiled.v = std::move(a);
}

class JsonParser {
public:
	static bool parse(const std::string& s, Json& out)
	{
		JsonParser p(s);
		p.ws();
		if (!p.value(out)) return false;
		p.ws();
		return p.i == s.size();
	}

private:
	explicit JsonParser(const std::string& s) : s(s) {}
	const std::string& s;
	size_t i = 0;
	int depth = 0;

	void ws() { while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) i++; }
	bool lit(const char* w)
	{
		size_t n = std::char_traits<char>::length(w);
		if (s.compare(i, n, w) != 0) return false;
		i += n;
		return true;
	}
	bool string(std::string& out)
	{
		if (i >= s.size() || s[i] != '"') return false;
		i++;
		while (i < s.size() && s[i] != '"') {
			char c = s[i++];
			if (c == '\\' && i < s.size()) {
				char e = s[i++];
				switch (e) {
				case 'n': out += '\n'; break;
				case 't': out += '\t'; break;
				case 'r': out += '\r'; break;
				case 'b': out += '\b'; break;
				case 'f': out += '\f'; break;
				case 'u': i += 4; out += '?'; break;  // config text only needs ASCII
				default: out += e;
				}
			} else {
				out += c;
			}
		}
		if (i >= s.size()) return false;
		i++;
		return true;
	}
	bool value(Json& v)
	{
		if (++depth > 64) return false;
		ws();
		bool ok = false;
		if (i >= s.size()) ok = false;
		else if (s[i] == '{') {
			v.type = Json::Obj;
			i++;
			ws();
			if (i < s.size() && s[i] == '}') { i++; ok = true; }
			else {
				while (true) {
					ws();
					std::string k;
					if (!string(k)) break;
					ws();
					if (i >= s.size() || s[i] != ':') break;
					i++;
					Json child;
					if (!value(child)) break;
					v.obj[k] = std::move(child);
					ws();
					if (i < s.size() && s[i] == ',') { i++; continue; }
					if (i < s.size() && s[i] == '}') { i++; ok = true; }
					break;
				}
			}
		} else if (s[i] == '[') {
			v.type = Json::Arr;
			i++;
			ws();
			if (i < s.size() && s[i] == ']') { i++; ok = true; }
			else {
				while (true) {
					Json child;
					if (!value(child)) break;
					v.arr.push_back(std::move(child));
					ws();
					if (i < s.size() && s[i] == ',') { i++; continue; }
					if (i < s.size() && s[i] == ']') { i++; ok = true; }
					break;
				}
			}
		} else if (s[i] == '"') {
			v.type = Json::Str;
			ok = string(v.str);
		} else if (lit("true")) { v.type = Json::Bool; v.b = true; ok = true; }
		else if (lit("false")) { v.type = Json::Bool; v.b = false; ok = true; }
		else if (lit("null")) { v.type = Json::Null; ok = true; }
		else {
			const char* b = s.c_str() + i;
			char* e = nullptr;
			v.num = std::strtod(b, &e);
			if (e != b) { v.type = Json::Num; i += size_t(e - b); ok = true; }
		}
		depth--;
		return ok;
	}
};

} // namespace mfx
