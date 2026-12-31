// device_parity_test.cpp - OS 間で利用できる機種に差が無いことを確かめる。
//
// - macOS 版と WinUSB 版の DriverHost_PX4.ini が、同じ機種 (Type、VID、PID、
//   受信機の System) を定義していること
// - すべての Type をホスト層の device factory が扱えること
// - Linux カーネルモジュールの USB ID 表が同じ VID/PID を持つこと
//
// INI は ASCII の key だけを読むため、WinUSB 版の CP932 と macOS 版の UTF-8 の
// どちらもそのまま扱える。

#include <cctype>
#include <cstdio>
#include <tuple>
#include <fstream>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "device_factory.hpp"

namespace {

/*
 * WinUSB 版の INI は VID/PID を持たず、INF が割り当てる DeviceInterfaceGUID で機種を
 * 識別する。比較は Type、DeviceInterfaceGUID、受信機の System で行い、VID/PID は
 * macOS 版の値を Linux 版との照合に使う。
 */
struct Device {
	std::string type;
	std::string interface_guid;
	unsigned vid = 0, pid = 0;
	unsigned xfer_packets = 0;
	bool has_no_raw_io = false;
	bool no_raw_io = true;
	std::set<std::string> systems;
	unsigned receiver_count = 0;
	std::string dth11_stream_mode;
	std::string dt181_stream_mode;
	std::string fz_stream_mode;
	bool operator<(const Device &o) const
	{
		return std::tie(type, interface_guid, systems) <
			std::tie(o.type, o.interface_guid, o.systems);
	}
};

std::string Upper(std::string s)
{
	for (auto &c : s)
		c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
	return s;
}

std::string Trim(std::string s)
{
	while (!s.empty() && (s.back() == '\r' || s.back() == ' ' || s.back() == '\t'))
		s.pop_back();
	size_t b = s.find_first_not_of(" \t");
	s = b == std::string::npos ? "" : s.substr(b);
	if (s.size() >= 2 && s.front() == '"' && s.back() == '"')
		s = s.substr(1, s.size() - 2);
	return s;
}

std::vector<Device> LoadIni(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	std::map<std::string, Device> by_def;
	std::string line, section;
	while (std::getline(in, line)) {
		line = Trim(line);
		if (line.empty() || line[0] == ';')
			continue;
		if (line[0] == '[') {
			section = line.substr(1, line.find(']') - 1);
			continue;
		}
		const size_t eq = line.find('=');
		if (eq == std::string::npos || section.rfind("DeviceDefinition", 0) != 0)
			continue;
		const std::string key = Trim(line.substr(0, eq)), value = Trim(line.substr(eq + 1));
		const std::string def = section.substr(0, section.find('.'));
		Device &d = by_def[def];
		if (section == def && key == "Type")
			d.type = value;
		else if (section == def && key == "DeviceInterfaceGUID")
			d.interface_guid = Upper(value);
		else if (section == def + ".Config" && key == "VendorId")
			d.vid = std::stoul(value, nullptr, 0);
		else if (section == def + ".Config" && key == "ProductId")
			d.pid = std::stoul(value, nullptr, 0);
		else if (section == def + ".Config" && key == "Dth11StreamMode")
			d.dth11_stream_mode = value;
		else if (section == def + ".Config" && key == "Dt181StreamMode")
			d.dt181_stream_mode = value;
		else if (section == def + ".Config" && key == "FzStreamMode")
			d.fz_stream_mode = value;
		else if (section == def + ".Config" && key == "XferPackets")
			d.xfer_packets = std::stoul(value, nullptr, 0);
		else if (section == def + ".Config" && key == "NoRawIo")
		{
			d.has_no_raw_io = true;
			d.no_raw_io = Upper(value) == "TRUE" || value == "1";
		}
		else if (section.find(".Receiver") != std::string::npos && key == "System") {
			++d.receiver_count;
			std::stringstream ss(value);
			std::string sys;
			while (std::getline(ss, sys, ','))
				d.systems.insert(Trim(sys));
		}
	}
	std::vector<Device> out;
	for (auto &kv : by_def)
		if (!kv.second.type.empty())
			out.push_back(kv.second);
	return out;
}

std::wstring Widen(const std::string &s)
{
	return std::wstring(s.begin(), s.end());
}

/* driver/linux/px4_usb.c の USB_DEVICE(vid, pid) と、PID 定数の #define を読む。 */
std::set<std::pair<unsigned, unsigned>> LoadLinuxIds(const std::string &root)
{
	std::map<std::string, unsigned> defs;
	std::set<std::pair<unsigned, unsigned>> ids;
	for (const char *f : { "/driver/linux/px4_usb.h", "/driver/linux/px4_usb.c" }) {
		std::ifstream in(root + f);
		std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
		std::regex def_re(R"(#define\s+(USB_(?:PID|VID)_\w+)\s+(0x[0-9a-fA-F]+))");
		for (std::sregex_iterator it(text.begin(), text.end(), def_re), end; it != end; ++it)
			defs[(*it)[1]] = std::stoul((*it)[2], nullptr, 16);
		/* USB_DEVICE と、複合デバイスの 1 つの interface だけを受け持つ USB_DEVICE_INTERFACE_NUMBER (3 つ目は interface の番号) */
		std::regex id_re(R"(USB_DEVICE(?:_INTERFACE_NUMBER)?\(\s*(\w+)\s*,\s*(\w+)\s*(?:,\s*\w+\s*)?\))");
		auto value = [&](const std::string &v) -> unsigned {
			return v.rfind("0x", 0) == 0 ? std::stoul(v, nullptr, 16) : defs[v];
		};
		for (std::sregex_iterator it(text.begin(), text.end(), id_re), end; it != end; ++it)
			ids.insert({ value((*it)[1]), value((*it)[2]) });
	}
	return ids;
}

} // namespace

int main()
{
	const std::string root = PX4_REPO_ROOT;
	const auto mac = LoadIni(root + "/macos/DriverHost_PX4.ini");
	const auto win = LoadIni(root + "/winusb/pkg/DriverHost_PX4/DriverHost_PX4.ini");
	bool ok = true;

	/*
	 * XCODE_CARD はUSBデバイスを持たない内蔵リーダー(Linuxユーザーランド版限定)で、
	 * WinUSB版・Linuxカーネルモジュールには意図的に存在しない。対称比較から除外する。
	 */
	const std::set<Device> mac_set(mac.begin(), mac.end()), win_set(win.begin(), win.end());
	for (const auto &d : mac_set)
		if (d.type != "XCODE_CARD" && !win_set.count(d)) {
			std::fprintf(stderr, "WinUSB INI lacks %s %s\n", d.type.c_str(), d.interface_guid.c_str());
			ok = false;
		}
	for (const auto &d : win_set)
		if (d.type != "XCODE_CARD" && !mac_set.count(d)) {
			std::fprintf(stderr, "macOS INI lacks %s %s\n", d.type.c_str(), d.interface_guid.c_str());
			ok = false;
		}
	/* DTV02A-5TS-P は共通 PXMLT 実装を使うため、macOS の USB ID 定義も必要。 */
	bool found_dtv02a_5ts_p = false;
	for (const auto &d : mac) {
		if (d.vid != 0x0511 || d.pid != 0x924e)
			continue;
		found_dtv02a_5ts_p = true;
		if (d.type != "PXMLT" || d.systems != std::set<std::string>{"ISDB-T", "ISDB-S"}) {
			std::fprintf(stderr, "DTV02A-5TS-P has an invalid macOS device definition\n");
			ok = false;
		}
	}
	if (!found_dtv02a_5ts_p) {
		std::fprintf(stderr, "macOS INI lacks DTV02A-5TS-P 0511:924e\n");
		ok = false;
	}
	for (const auto &d : mac_set)
		if (px4::ParseDeviceType(Widen(d.type)) == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=%s\n", d.type.c_str());
			ok = false;
		}

	/*
	 * XCODE_CARD: USB VID/PIDを持たない内蔵カードリーダー。全ゼロのDeviceInterfaceGUID
	 * (USB探索を迂回する印)で、Receiverを持たないこと(systemsが空集合)を確認する。
	 */
	{
		bool found_xcode_card = false;
		for (const auto &d : mac) {
			if (d.type != "XCODE_CARD")
				continue;
			found_xcode_card = true;
			if (!d.systems.empty()) {
				std::fprintf(stderr, "macOS XCODE_CARD must not expose a receiver\n");
				ok = false;
			}
			if (d.interface_guid != "{00000000-0000-0000-0000-000000000000}") {
				std::fprintf(stderr, "macOS XCODE_CARD must use the all-zero DeviceInterfaceGUID\n");
				ok = false;
			}
		}
		if (!found_xcode_card) {
			std::fprintf(stderr, "macOS INI lacks XCODE_CARD\n");
			ok = false;
		}
		if (px4::ParseDeviceType(L"XCODE_CARD") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=XCODE_CARD\n");
			ok = false;
		}
	}
	for (const auto &[os_name, devices] : {
		std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
		std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
		bool found_torne = false;
		for (const auto &d : *devices) {
			if (d.type != "TORNE")
				continue;
			found_torne = true;
			if (d.systems != std::set<std::string>{"ISDB-T"}) {
				std::fprintf(stderr, "%s TORNE must expose one ISDB-T receiver\n", os_name);
				ok = false;
			}
			if (std::string(os_name) == "macOS" &&
			    (d.vid != 0x054c || d.pid != 0x04b2)) {
				std::fprintf(stderr, "macOS TORNE has %04x:%04x, expected 054c:04b2\n",
					d.vid, d.pid);
				ok = false;
			}
			if (std::string(os_name) == "WinUSB" && d.interface_guid.empty()) {
				std::fprintf(stderr, "WinUSB TORNE lacks DeviceInterfaceGUID\n");
				ok = false;
			}
		}
		if (!found_torne) {
			std::fprintf(stderr, "%s INI lacks TORNE 054c:04b2\n", os_name);
			ok = false;
		}
	}
	if (px4::ParseDeviceType(L"TORNE") == px4::DeviceType::UNKNOWN) {
		std::fprintf(stderr, "device factory does not know Type=TORNE\n");
		ok = false;
	}
	std::string torne_interface_guid;
	for (const auto &d : win)
		if (d.type == "TORNE")
			torne_interface_guid = d.interface_guid;
	std::ifstream torne_inf(root + "/winusb/pkg/inf/Torne.inf", std::ios::binary);
	const std::string torne_inf_text((std::istreambuf_iterator<char>(torne_inf)),
					 std::istreambuf_iterator<char>());
	if (torne_interface_guid.empty() ||
	    torne_inf_text.find("USB\\VID_054C&PID_04B2") == std::string::npos ||
	    torne_inf_text.find(torne_interface_guid) == std::string::npos) {
		std::fprintf(stderr, "Torne.inf does not match the WinUSB device definition\n");
		ok = false;
	}
	/*
	 * GV-MVP/XZ: 地上波 1 受信機。macOS の機種定義が VID/PID を持ち、WinUSB の INF が同じ DeviceInterfaceGUID と
	 * ハードウェア ID を持つこと。
	 */
	for (const auto &[os_name, devices] : {
		std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
		std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
		bool found_xz = false;
		for (const auto &d : *devices) {
			if (d.type != "XZ")
				continue;
			found_xz = true;
			if (d.systems != std::set<std::string>{"ISDB-T"}) {
				std::fprintf(stderr, "%s XZ must expose one ISDB-T receiver\n", os_name);
				ok = false;
			}
			if (d.vid != 0x04bb || d.pid != 0x0530) {
				std::fprintf(stderr, "%s XZ has %04x:%04x, expected 04bb:0530\n", os_name, d.vid, d.pid);
				ok = false;
			}
			if (d.interface_guid.empty()) {
				std::fprintf(stderr, "%s XZ lacks DeviceInterfaceGUID\n", os_name);
				ok = false;
			}
		}
		if (!found_xz) {
			std::fprintf(stderr, "%s INI lacks XZ 04bb:0530\n", os_name);
			ok = false;
		}
	}
	if (px4::ParseDeviceType(L"XZ") == px4::DeviceType::UNKNOWN) {
		std::fprintf(stderr, "device factory does not know Type=XZ\n");
		ok = false;
	}
	std::string xz_interface_guid;
	for (const auto &d : win)
		if (d.type == "XZ")
			xz_interface_guid = d.interface_guid;
	std::ifstream xz_inf(root + "/winusb/pkg/inf/GV-MVP-XZ.inf", std::ios::binary);
	const std::string xz_inf_text((std::istreambuf_iterator<char>(xz_inf)), std::istreambuf_iterator<char>());
	if (xz_interface_guid.empty() || xz_inf_text.find("USB\\VID_04BB&PID_0530") == std::string::npos ||
	    xz_inf_text.find(xz_interface_guid) == std::string::npos) {
		std::fprintf(stderr, "GV-MVP-XZ.inf does not match the WinUSB device definition\n");
		ok = false;
	}
	/*
	 * TurboSight TBS 5530: 地上波 1 受信機。macOS と WinUSB の機種定義が同じ VID/PID を持ち、WinUSB の INF が同じ
	 * DeviceInterfaceGUID とハードウェア ID を持つこと。
	 */
	for (const auto &[os_name, devices] : {
		std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
		std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
		bool found_tbs = false;
		for (const auto &d : *devices) {
			if (d.type != "TBS5530")
				continue;
			found_tbs = true;
			if (d.systems != std::set<std::string>{"ISDB-T"}) {
				std::fprintf(stderr, "%s TBS5530 must expose one ISDB-T receiver\n", os_name);
				ok = false;
			}
			if (d.vid != 0x734c || d.pid != 0x5530) {
				std::fprintf(stderr, "%s TBS5530 has %04x:%04x, expected 734c:5530\n", os_name, d.vid, d.pid);
				ok = false;
			}
			if (d.interface_guid.empty()) {
				std::fprintf(stderr, "%s TBS5530 lacks DeviceInterfaceGUID\n", os_name);
				ok = false;
			}
		}
		if (!found_tbs) {
			std::fprintf(stderr, "%s INI lacks TBS5530 734c:5530\n", os_name);
			ok = false;
		}
	}
	if (px4::ParseDeviceType(L"TBS5530") == px4::DeviceType::UNKNOWN) {
		std::fprintf(stderr, "device factory does not know Type=TBS5530\n");
		ok = false;
	}
	std::string tbs_interface_guid;
	for (const auto &d : win)
		if (d.type == "TBS5530")
			tbs_interface_guid = d.interface_guid;
	std::ifstream tbs_inf(root + "/winusb/pkg/inf/TBS5530.inf", std::ios::binary);
	const std::string tbs_inf_text((std::istreambuf_iterator<char>(tbs_inf)), std::istreambuf_iterator<char>());
	if (tbs_interface_guid.empty() || tbs_inf_text.find("USB\\VID_734C&PID_5530") == std::string::npos ||
	    tbs_inf_text.find(tbs_interface_guid) == std::string::npos) {
		std::fprintf(stderr, "TBS5530.inf does not match the WinUSB device definition\n");
		ok = false;
	}
	/*
	 * PIX-DT295 系: Rev.01 (06b8:103b)、Rev.02 (06b8:105c)、PIX-DT195 (06b8:103a)。
	 * それぞれ別の DeviceInterfaceGUID を持ち、WinUSB の INF が同じ GUID とハードウェア ID を持つこと。
	 */
	{
		const std::set<unsigned> dt295_pids = { 0x103a, 0x103b, 0x105c };
		std::string inf_path = root + "/winusb/pkg/inf/PIX-DT295.inf";
		std::ifstream dt295_inf(inf_path, std::ios::binary);
		const std::string dt295_inf_text((std::istreambuf_iterator<char>(dt295_inf)), std::istreambuf_iterator<char>());
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			std::set<unsigned> found;
			for (const auto &d : *devices) {
				if (d.type != "DT295")
					continue;
				found.insert(d.pid);
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s DT295 must expose one ISDB-T receiver\n", os_name);
					ok = false;
				}
				if (d.vid != 0x06b8) {
					std::fprintf(stderr, "%s DT295 has vendor %04x, expected 06b8\n", os_name, d.vid);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s DT295 lacks DeviceInterfaceGUID\n", os_name);
					ok = false;
				}
				if (std::string(os_name) == "WinUSB" && dt295_inf_text.find(d.interface_guid) == std::string::npos) {
					std::fprintf(stderr, "PIX-DT295.inf lacks the DeviceInterfaceGUID %s\n", d.interface_guid.c_str());
					ok = false;
				}
			}
			if (found != dt295_pids) {
				std::fprintf(stderr, "%s INI must define DT295 Rev.01, Rev.02 and DT195\n", os_name);
				ok = false;
			}
		}
		if (dt295_inf_text.find("USB\\VID_06B8&PID_103B") == std::string::npos ||
		    dt295_inf_text.find("USB\\VID_06B8&PID_105C") == std::string::npos ||
		    dt295_inf_text.find("USB\\VID_06B8&PID_103A") == std::string::npos) {
			std::fprintf(stderr, "PIX-DT295.inf lacks a hardware ID\n");
			ok = false;
		}
		if (px4::ParseDeviceType(L"DT295") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=DT295\n");
			ok = false;
		}
	}
	/*
	 * BUFFALO DT-H11/U2 (0411:01da) と DT-H71/U2 (0411:01ff、地上波側だけ): 地上波 1 受信機 (カードリーダーは
	 * 持たない)。どちらも Type=DTH11 で、機器情報のキット名から手順を選ぶ。WinUSB の INF が同じ
	 * DeviceInterfaceGUID とハードウェア ID を持つこと。
	 */
	{
		struct DthModel {
			unsigned pid;
			const char *inf_name;
			const char *hardware_id;
		};
		const DthModel dth_models[] = {
			{0x01da, "BUFFALO-DT-H11U2.inf", "USB\\VID_0411&PID_01DA"},
			{0x01ff, "BUFFALO-DT-H71U2.inf", "USB\\VID_0411&PID_01FF"},
		};
		std::map<unsigned, std::string> dth_inf_text;
		for (const auto &model : dth_models) {
			std::ifstream dth_inf(root + "/winusb/pkg/inf/" + model.inf_name, std::ios::binary);
			dth_inf_text[model.pid].assign((std::istreambuf_iterator<char>(dth_inf)), std::istreambuf_iterator<char>());
			if (dth_inf_text[model.pid].find(model.hardware_id) == std::string::npos) {
				std::fprintf(stderr, "%s lacks the hardware ID\n", model.inf_name);
				ok = false;
			}
		}
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			std::map<unsigned, unsigned> count;
			for (const auto &d : *devices) {
				if (d.type != "DTH11")
					continue;
				const DthModel *model = nullptr;
				for (const auto &m : dth_models)
					if (d.vid == 0x0411 && d.pid == m.pid)
						model = &m;
				if (!model) {
					std::fprintf(stderr, "%s DTH11 has %04x:%04x, expected 0411:01da or 0411:01ff\n", os_name, d.vid, d.pid);
					ok = false;
					continue;
				}
				count[model->pid]++;
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s DTH11 %04x must expose one ISDB-T receiver\n", os_name, d.pid);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s DTH11 %04x lacks DeviceInterfaceGUID\n", os_name, d.pid);
					ok = false;
				}
				/* 受信のモードは device (既定) か raw。raw を拒否する DT-H11/U2 (0x01da) の同梱の定義は raw にしない */
				if (!d.dth11_stream_mode.empty() && d.dth11_stream_mode != "device" && d.dth11_stream_mode != "raw") {
					std::fprintf(stderr, "%s DTH11 %04x has an invalid Dth11StreamMode '%s'\n", os_name, d.pid,
						     d.dth11_stream_mode.c_str());
					ok = false;
				}
				if (d.pid == 0x01da && d.dth11_stream_mode == "raw") {
					std::fprintf(stderr, "%s DTH11 01da must not use Dth11StreamMode=raw (the firmware rejects it)\n", os_name);
					ok = false;
				}
				if (std::string(os_name) == "WinUSB" && dth_inf_text[model->pid].find(d.interface_guid) == std::string::npos) {
					std::fprintf(stderr, "%s lacks the DeviceInterfaceGUID %s\n", model->inf_name, d.interface_guid.c_str());
					ok = false;
				}
			}
			for (const auto &model : dth_models) {
				if (count[model.pid] != 1) {
					std::fprintf(stderr, "%s INI must define DTH11 %04x exactly once\n", os_name, model.pid);
					ok = false;
				}
			}
		}
		if (px4::ParseDeviceType(L"DTH11") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=DTH11\n");
			ok = false;
		}
	}
	/*
	 * PIXELA PIX-DT181-PU0 (06b8:102b): 地上波 1 受信機 (カードの提供は段階 4)。Type=DT181 の定義は
	 * 両方の INI に 1 つだけ。同梱の定義の Dt181StreamMode は device (段階 3 の範囲) で、
	 * WinUSB の INF が同じ DeviceInterfaceGUID とハードウェア ID を持つこと。
	 */
	{
		std::ifstream dt181_inf(root + "/winusb/pkg/inf/PIX-DT181.inf", std::ios::binary);
		const std::string dt181_inf_text((std::istreambuf_iterator<char>(dt181_inf)), std::istreambuf_iterator<char>());
		if (dt181_inf_text.find("USB\\VID_06B8&PID_102B") == std::string::npos) {
			std::fprintf(stderr, "PIX-DT181.inf lacks the hardware ID\n");
			ok = false;
		}
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			int count = 0;
			for (const auto &d : *devices) {
				if (d.type != "DT181")
					continue;
				count++;
				if (d.vid != 0x06b8 || d.pid != 0x102b) {
					std::fprintf(stderr, "%s DT181 has %04x:%04x, expected 06b8:102b\n", os_name, d.vid, d.pid);
					ok = false;
				}
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s DT181 must expose one ISDB-T receiver\n", os_name);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s DT181 lacks DeviceInterfaceGUID\n", os_name);
					ok = false;
				}
				/* 受信のモードは device、raw、raw_fix のいずれか。同梱の定義は device (段階 3 の範囲) */
				if (d.dt181_stream_mode != "device" && d.dt181_stream_mode != "raw" &&
				    d.dt181_stream_mode != "raw_fix") {
					std::fprintf(stderr, "%s DT181 has an invalid Dt181StreamMode '%s'\n", os_name,
						     d.dt181_stream_mode.c_str());
					ok = false;
				}
				if (d.dt181_stream_mode != "device") {
					std::fprintf(stderr, "%s DT181 bundled Dt181StreamMode must be device, got '%s'\n", os_name,
						     d.dt181_stream_mode.c_str());
					ok = false;
				}
				if (std::string(os_name) == "WinUSB" && dt181_inf_text.find(d.interface_guid) == std::string::npos) {
					std::fprintf(stderr, "PIX-DT181.inf lacks the DeviceInterfaceGUID %s\n", d.interface_guid.c_str());
					ok = false;
				}
			}
			if (count != 1) {
				std::fprintf(stderr, "%s INI must define DT181 exactly once (got %d)\n", os_name, count);
				ok = false;
			}
		}
		if (px4::ParseDeviceType(L"DT181") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=DT181\n");
			ok = false;
		}
	}
	/*
	 * GV-MVP/FZ 系: GV-MVP/FZ (04bb:0533)、GV-MVP/FZ/WH (04bb:0539)、GV-MVP/FZ-LO (04bb:053e)、
	 * GV-DTX051 (04bb:053d)、GV-M2TV (04bb:053a)。5 機種とも Type=FZ で、地上波 1 受信機と内蔵カード。
	 * 実装は MB86 共通層 (boot0 直接方式) で、ファームウェア前提の設定 (FzStreamMode 等) は持たない。
	 * WinUSB の INF (I-ODATA-GV-MVP-FZ.inf) に 5 機種のハードウェア ID があることも照合する。
	 */
	{
		const std::set<unsigned> fz_pids = { 0x0533, 0x0539, 0x053e, 0x053d, 0x053a };
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			std::set<unsigned> found;
			for (const auto &d : *devices) {
				if (d.type != "FZ")
					continue;
				found.insert(d.pid);
				if (d.vid != 0x04bb || !fz_pids.count(d.pid)) {
					std::fprintf(stderr, "%s FZ has %04x:%04x, expected 04bb:0533/0539/053e/053d/053a\n", os_name, d.vid, d.pid);
					ok = false;
				}
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s FZ %04x must expose one ISDB-T receiver\n", os_name, d.pid);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s FZ %04x lacks DeviceInterfaceGUID\n", os_name, d.pid);
					ok = false;
				}
			}
			if (found != fz_pids) {
				std::fprintf(stderr, "%s INI must define all five FZ models\n", os_name);
				ok = false;
			}
		}
		{
			std::string inf_path = root + "/winusb/pkg/inf/I-ODATA-GV-MVP-FZ.inf";
			std::ifstream fz_inf(inf_path, std::ios::binary);
			const std::string fz_inf_text((std::istreambuf_iterator<char>(fz_inf)), std::istreambuf_iterator<char>());
			for (unsigned pid : fz_pids) {
				char hw_id[32];
				std::snprintf(hw_id, sizeof(hw_id), "USB\\VID_04BB&PID_%04X", pid);
				if (fz_inf_text.find(hw_id) == std::string::npos) {
					std::fprintf(stderr, "I-ODATA-GV-MVP-FZ.inf lacks %s\n", hw_id);
					ok = false;
				}
			}
		}
		if (px4::ParseDeviceType(L"FZ") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=FZ\n");
			ok = false;
		}
	}
	/*
	 * GV-MVP/HZ2W: 内蔵カードリーダーだけ (受信機の定義なし)。warm (04bb:0526) だけを Type=HZ2W で定義する。
	 * cold (1738:5211) は ASV5211 を使う機器で共通のため、機種名のない Type=ASV5211 の定義と INF (ASICEN-ASV5211.inf) が受け持つ。
	 * どちらも WinUSB の INF に同じ DeviceInterfaceGUID と USB ID がある。
	 */
	{
		struct Spec {
			const char *type;
			const char *inf;
			std::pair<unsigned, unsigned> id; /* VID と PID の組。Windows の cold の VID を warm と取り違えると、ホストが定義を拒否する */
			const char *other_id_in_inf;      /* この INF に含まれてはならない USB ID (cold と warm の束ねの重なり) */
			unsigned receivers;               /* 定義する受信機の数 (ISDB-T)。cold の定義は 0 */
		};
		const Spec specs[] = {
			{ "HZ2W", "I-ODATA-GV-MVP-HZ2W.inf", { 0x04bb, 0x0526 }, "USB\\VID_1738&PID_5211", 2 },
			{ "ASV5211", "ASICEN-ASV5211.inf", { 0x1738, 0x5211 }, "USB\\VID_04BB&PID_0526", 0 },
		};
		for (const auto &spec : specs) {
			std::ifstream inf(root + "/winusb/pkg/inf/" + spec.inf, std::ios::binary);
			const std::string inf_text((std::istreambuf_iterator<char>(inf)), std::istreambuf_iterator<char>());
			for (const auto &[os_name, devices] : {
				std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
				std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
				std::set<std::pair<unsigned, unsigned>> found;
				for (const auto &d : *devices) {
					if (d.type != spec.type)
						continue;
					if (d.receiver_count != spec.receivers ||
					    (spec.receivers && d.systems != std::set<std::string>{ "ISDB-T" })) {
						std::fprintf(stderr, "%s %s must define %u ISDB-T receiver(s), found %u\n",
							     os_name, spec.type, spec.receivers, d.receiver_count);
						ok = false;
					}
					if (d.interface_guid.empty()) {
						std::fprintf(stderr, "%s %s lacks DeviceInterfaceGUID\n", os_name, spec.type);
						ok = false;
					}
					if (std::string(os_name) == "WinUSB" && inf_text.find(d.interface_guid) == std::string::npos) {
						std::fprintf(stderr, "%s lacks the DeviceInterfaceGUID %s\n", spec.inf, d.interface_guid.c_str());
						ok = false;
					}
					found.insert({ d.vid, d.pid });
				}
				if (found != std::set<std::pair<unsigned, unsigned>>{ spec.id }) {
					std::fprintf(stderr, "%s INI must define exactly one %s definition for %04x:%04x\n",
						     os_name, spec.type, spec.id.first, spec.id.second);
					ok = false;
				}
			}
			char hwid[64];
			std::snprintf(hwid, sizeof(hwid), "USB\\VID_%04X&PID_%04X", spec.id.first, spec.id.second);
			if (inf_text.find(hwid) == std::string::npos) {
				std::fprintf(stderr, "%s lacks the hardware ID %s\n", spec.inf, hwid);
				ok = false;
			}
			if (inf_text.find(spec.other_id_in_inf) != std::string::npos) {
				std::fprintf(stderr, "%s must not bind %s (the cold and warm INFs would overlap)\n", spec.inf, spec.other_id_in_inf);
				ok = false;
			}
		}
		/* 旧い cold の定義 (Type=HZ2W で 1738:5211) が残っていないこと。Hz2wDevice は、これを理由付きで拒否する。 */
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			for (const auto &d : *devices) {
				if (d.vid == 0x1738 && d.pid == 0x5211 && d.type != "ASV5211") {
					std::fprintf(stderr, "%s INI defines 1738:5211 with Type=%s; it must be Type=ASV5211\n", os_name, d.type.c_str());
					ok = false;
				}
			}
		}
		for (const wchar_t *name : { L"HZ2W", L"ASV5211" }) {
			if (px4::ParseDeviceType(name) == px4::DeviceType::UNKNOWN) {
				std::fprintf(stderr, "device factory does not know Type=%ls\n", name);
				ok = false;
			}
		}
	}
	/*
	 * QRS-UT100B: 地上波 1 受信機と内蔵カード。warm (3275:7020) だけを定義し、cold (1738:5211) は Type=ASV5211 の定義が firmware を送る。
	 * WinUSB の INF に、同じ DeviceInterfaceGUID と USB ID がある。
	 */
	{
		std::ifstream ut100b_inf(root + "/winusb/pkg/inf/Quixun-QRS-UT100B.inf", std::ios::binary);
		const std::string ut100b_inf_text((std::istreambuf_iterator<char>(ut100b_inf)), std::istreambuf_iterator<char>());
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			int found = 0;
			for (const auto &d : *devices) {
				if (d.type != "UT100B")
					continue;
				found++;
				if (d.vid != 0x3275 || d.pid != 0x7020) {
					std::fprintf(stderr, "%s UT100B must be 3275:7020 (got %04x:%04x)\n", os_name, d.vid, d.pid);
					ok = false;
				}
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s UT100B must have exactly one ISDB-T receiver\n", os_name);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s UT100B lacks DeviceInterfaceGUID\n", os_name);
					ok = false;
				}
				if (std::string(os_name) == "WinUSB" && ut100b_inf_text.find(d.interface_guid) == std::string::npos) {
					std::fprintf(stderr, "Quixun-QRS-UT100B.inf lacks the DeviceInterfaceGUID %s\n", d.interface_guid.c_str());
					ok = false;
				}
			}
			if (found != 1) {
				std::fprintf(stderr, "%s INI must define exactly one UT100B (got %d)\n", os_name, found);
				ok = false;
			}
		}
		if (ut100b_inf_text.find("USB\\VID_3275&PID_7020") == std::string::npos) {
			std::fprintf(stderr, "Quixun-QRS-UT100B.inf lacks a hardware ID\n");
			ok = false;
		}
		if (px4::ParseDeviceType(L"UT100B") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=UT100B\n");
			ok = false;
		}
	}
	/*
	 * I-O DATA GV-MACTV: 地上波 1 受信機と内蔵カード。warm (04bb:0523) だけを定義し、cold (1738:5211) は Type=ASV5211 の定義が firmware を送る。
	 * WinUSB の INF に、同じ DeviceInterfaceGUID と USB ID がある。
	 */
	{
		std::ifstream mactv_inf(root + "/winusb/pkg/inf/I-ODATA-GV-MACTV.inf", std::ios::binary);
		const std::string mactv_inf_text((std::istreambuf_iterator<char>(mactv_inf)), std::istreambuf_iterator<char>());
		for (const auto &[os_name, devices] : {
			std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
			std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
			int found = 0;
			for (const auto &d : *devices) {
				if (d.type != "MACTV")
					continue;
				found++;
				if (d.vid != 0x04bb || d.pid != 0x0523) {
					std::fprintf(stderr, "%s MACTV must be 04bb:0523 (got %04x:%04x)\n", os_name, d.vid, d.pid);
					ok = false;
				}
				if (d.systems != std::set<std::string>{"ISDB-T"}) {
					std::fprintf(stderr, "%s MACTV must have exactly one ISDB-T receiver\n", os_name);
					ok = false;
				}
				if (d.interface_guid.empty()) {
					std::fprintf(stderr, "%s MACTV lacks DeviceInterfaceGUID\n", os_name);
					ok = false;
				}
				if (std::string(os_name) == "WinUSB" && mactv_inf_text.find(d.interface_guid) == std::string::npos) {
					std::fprintf(stderr, "I-ODATA-GV-MACTV.inf lacks the DeviceInterfaceGUID %s\n", d.interface_guid.c_str());
					ok = false;
				}
			}
			if (found != 1) {
				std::fprintf(stderr, "%s INI must define exactly one MACTV (got %d)\n", os_name, found);
				ok = false;
			}
		}
		if (mactv_inf_text.find("USB\\VID_04BB&PID_0523") == std::string::npos) {
			std::fprintf(stderr, "I-ODATA-GV-MACTV.inf lacks a hardware ID\n");
			ok = false;
		}
		if (px4::ParseDeviceType(L"MACTV") == px4::DeviceType::UNKNOWN) {
			std::fprintf(stderr, "device factory does not know Type=MACTV\n");
			ok = false;
		}
	}
	for (const auto &[os_name, devices] : {
		std::pair<const char *, const std::vector<Device> *>{"macOS", &mac},
		std::pair<const char *, const std::vector<Device> *>{"WinUSB", &win}}) {
		bool found_t230c = false;
		for (const auto &d : *devices) {
			if (d.type != "T230C") {
				if (d.has_no_raw_io) {
					std::fprintf(stderr, "%s %s has T230C-only NoRawIo config\n",
						os_name, d.type.c_str());
					ok = false;
				}
				continue;
			}
			found_t230c = true;
			if (d.xfer_packets != 22) {
				std::fprintf(stderr, "%s T230C XferPackets=%u, expected 22\n",
					os_name, d.xfer_packets);
				ok = false;
			}
			if (!d.has_no_raw_io || d.no_raw_io) {
				std::fprintf(stderr, "%s T230C NoRawIo=%s, expected false\n",
					os_name, d.has_no_raw_io ? (d.no_raw_io ? "true" : "false") : "missing");
				ok = false;
			}
		}
		if (!found_t230c) {
			std::fprintf(stderr, "%s INI lacks T230C transfer configuration\n", os_name);
			ok = false;
		}
	}

	/*
	 * Linux 版の未対応機種。ここに無い差は失敗にする。
	 */
	const std::set<std::pair<unsigned, unsigned>> linux_pending = {
		/*
		 * cold (1738:5211) への firmware の送信は、ユーザー空間のホスト (WinUSB、macOS、libusb) だけが行い、
		 * カーネルモジュールは、firmware を送った後の warm (GV-MVP/HZ2W の 04bb:0526) だけを扱う。
		 */
		{0x1738, 0x5211},
		/* DT-H11/U2 と DT-H71/U2 は device モードのリンク暗号 (CEPM) をユーザー空間のホストだけで扱い、カーネルモジュールは未対応。 */
		{0x0411, 0x01da},
		{0x0411, 0x01ff},
		/* PIX-DT181-PU0 はセッション確立の暗号 (RSA と AES-CTR) をユーザー空間のホストだけで扱い、カーネルモジュールは未対応 (DT-H11/U2 と同じ理由)。 */
		{0x06b8, 0x102b},
		/* GV-MVP/FZ 系は、カーネルモジュールが MB86 共通層 (boot0 直接方式) で扱うため、未対応の一覧には入れない。 */
	};
	const auto linux_ids = LoadLinuxIds(root);
	if (linux_ids.empty()) {
		std::fprintf(stderr, "Linux USB ID table could not be read\n");
		ok = false;
	}
	if (!linux_ids.count({0x054c, 0x04b2})) {
		std::fprintf(stderr, "Linux lacks TORNE 054c:04b2\n");
		ok = false;
	}
	if (!linux_ids.count({0x04bb, 0x0530})) {
		std::fprintf(stderr, "Linux lacks XZ 04bb:0530\n");
		ok = false;
	}
	for (const auto &d : mac_set) {
		if (d.type == "XCODE_CARD")
			continue;
		const std::pair<unsigned, unsigned> id(d.vid, d.pid);
		const bool in_linux = linux_ids.count(id) != 0;
		if (!in_linux && !linux_pending.count(id)) {
			std::fprintf(stderr, "Linux lacks %s %04x:%04x\n", d.type.c_str(), d.vid, d.pid);
			ok = false;
		} else if (!in_linux) {
			std::printf("pending on Linux: %s %04x:%04x\n", d.type.c_str(), d.vid, d.pid);
		} else if (linux_pending.count(id)) {
			std::fprintf(stderr, "remove %04x:%04x from linux_pending\n", d.vid, d.pid);
			ok = false;
		}
	}
	std::printf("devices: %zu, Linux USB IDs: %zu\n", mac_set.size(), linux_ids.size());
	return ok ? 0 : 1;
}
