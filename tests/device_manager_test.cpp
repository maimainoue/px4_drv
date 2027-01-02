// device_manager_test.cpp - USB 抜去の処理が、機器一覧の利用者を待たせないことを確かめる。
//
// 本番の DeviceManager を、模擬の通知、機器生成、機器へリンクする。WinUSB 版と libusb 版の
// device_manager.cpp は別のファイルのため、それぞれのビルドで同じ試験を実行する。

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "device_manager.hpp"

namespace {

const GUID kInterfaceGuid = { 0x5d1f0b52, 0x7c1e, 0x4a0d, { 0x9b, 0x35, 0x21, 0x6e, 0x08, 0xc4, 0xfa, 0x17 } };

/* 一覧の操作は通常 1 ミリ秒もかからない。負荷の高い環境で誤って失敗しない長さにする */
constexpr auto kLimit = std::chrono::seconds(5);

px4::DeviceNotifyHandler *g_handler = nullptr;

/* SetAvailability(false) を、進行中の選局を待つ機種と同じように止める */
class Gate final {
public:
	void Close()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		closed_ = true;
		entered_ = false;
	}
	void Open()
	{
		{
			std::lock_guard<std::mutex> lock(mutex_);
			closed_ = false;
		}
		cond_.notify_all();
	}
	void Pass()
	{
		std::unique_lock<std::mutex> lock(mutex_);
		entered_ = true;
		cond_.notify_all();
		cond_.wait(lock, [this] { return !closed_; });
	}
	bool WaitEntered()
	{
		std::unique_lock<std::mutex> lock(mutex_);
		return cond_.wait_for(lock, kLimit, [this] { return entered_; });
	}

private:
	std::mutex mutex_;
	std::condition_variable cond_;
	bool closed_ = false;
	bool entered_ = false;
};

Gate g_gate;
std::atomic<int> g_unavailable_calls(0);
std::atomic<int> g_destroyed(0);
std::atomic<int> g_destroyed_while_available(0);

class MockDevice final : public px4::DeviceBase {
public:
	MockDevice(const std::wstring &path, const px4::DeviceDefinition &definition,
		   std::uintptr_t index, px4::ReceiverManager &receiver_manager)
		: DeviceBase(path, definition, index, receiver_manager),
		  blocks_(path == L"slow")
	{
		card_reader_name_ = path;
	}
	~MockDevice() override
	{
		if (available_)
			g_destroyed_while_available++;
		g_destroyed++;
	}
	int Init() override { return 0; }
	void Term() override {}
	void SetAvailability(bool available) override
	{
		if (blocks_)
			g_gate.Pass();
		available_ = available;
		if (!available)
			g_unavailable_calls++;
	}
	px4::ReceiverBase *GetReceiver(int) const override { return nullptr; }
	bool HasCardReader() const noexcept override { return true; }
	bool IsAvailable() const { return available_; }

private:
	const bool blocks_;
	std::atomic_bool available_{ true };
};

int g_failures = 0;

void Check(bool condition, const char *what)
{
	if (condition)
		return;
	std::fprintf(stderr, "FAIL: %s\n", what);
	g_failures++;
}

void Notify(px4::DeviceNotifyType type, const wchar_t *path)
{
	g_handler->Handle(type, kInterfaceGuid, path);
}

/* 選局の完了を待つ機器の抜去中も、別の機器の列挙と検索が進むこと */
void TestListIsUsableDuringRemoval(px4::DeviceManager &manager)
{
	Notify(px4::DeviceNotifyType::ARRIVAL, L"slow");
	Notify(px4::DeviceNotifyType::ARRIVAL, L"other");
	Check(manager.ListCardReaders() == std::vector<std::wstring>({ L"other", L"slow" }),
	      "both readers are listed after arrival");

	const std::uint64_t generation = manager.GetCardReaderGeneration();
	g_unavailable_calls = 0;
	g_destroyed = 0;
	g_gate.Close();
	std::thread removal([] { Notify(px4::DeviceNotifyType::REMOVE, L"slow"); });
	Check(g_gate.WaitEntered(), "SetAvailability(false) is called on removal");

	auto query = std::async(std::launch::async, [&manager] {
		const auto readers = manager.ListCardReaders();
		const bool removed_hidden = !manager.FindCardReader(L"slow");
		const bool other_found = !!manager.FindCardReader(L"other");
		manager.RequiresResidentHost();
		return readers == std::vector<std::wstring>({ L"other" }) &&
			removed_hidden && other_found;
	});
	const bool finished = query.wait_for(kLimit) == std::future_status::ready;
	Check(finished, "the device list stays usable while SetAvailability(false) waits");
	Check(manager.GetCardReaderGeneration() == generation + 1,
	      "the generation changes before SetAvailability(false) returns");
	Check(g_destroyed == 0, "the device outlives SetAvailability(false)");

	/* 失敗したときも待機中のスレッドを回収できるよう、結果によらず先へ進める */
	g_gate.Open();
	removal.join();
	Check(query.get(), "only the remaining reader is visible during removal");
	Check(g_unavailable_calls == 1 && g_destroyed == 1,
	      "the removed device is invalidated once and destroyed");

	Notify(px4::DeviceNotifyType::REMOVE, L"other");
	Check(manager.ListCardReaders().empty(), "no reader remains");
}

/* 抜去の前に取得した参照が残る機器も、Remove() が戻るまでに利用不可になること */
void TestHeldReferenceBecomesUnavailable(px4::DeviceManager &manager)
{
	Notify(px4::DeviceNotifyType::ARRIVAL, L"held");
	auto held = std::dynamic_pointer_cast<MockDevice>(manager.FindCardReader(L"held"));
	Check(held && held->IsAvailable(), "the arrived device is available");
	if (!held)
		return;

	g_destroyed = 0;
	Notify(px4::DeviceNotifyType::REMOVE, L"held");
	Check(!held->IsAvailable(), "a held reference becomes unavailable");
	Check(g_destroyed == 0, "a held reference keeps the device alive");

	/* 同じパスへの挿し直しは、古い参照とは別の機器として登録する */
	Notify(px4::DeviceNotifyType::ARRIVAL, L"held");
	auto current = manager.FindCardReader(L"held");
	Check(current && current != held, "re-arrival registers a new device");
	current.reset();
	Notify(px4::DeviceNotifyType::REMOVE, L"held");
}

void TestUnknownPathIsIgnored(px4::DeviceManager &manager)
{
	const std::uint64_t generation = manager.GetCardReaderGeneration();
	Notify(px4::DeviceNotifyType::REMOVE, L"missing");
	Check(manager.GetCardReaderGeneration() == generation, "an unknown path changes nothing");
}

} // namespace

namespace px4 {

#if defined(__APPLE__) || defined(PX4_USERLAND)
DeviceNotifier::DeviceNotifier(DeviceNotifyHandler *handler,
			       std::unordered_map<uint32_t, GUID> vidpid_to_guid)
	: handler_(handler), vidpid_to_guid_(std::move(vidpid_to_guid)),
	  hotplug_handle_(0), running_(false)
#else
DeviceNotifier::DeviceNotifier(DeviceNotifyHandler *handler)
	: handler_(handler), hinst_(nullptr), hwnd_(nullptr), notify_handle_(nullptr),
	  ready_(false)
#endif
{
	g_handler = handler_;
}

DeviceNotifier::~DeviceNotifier()
{
	g_handler = nullptr;
}

DeviceBase::DeviceBase(const std::wstring &, const DeviceDefinition &device_def,
		       std::uintptr_t, ReceiverManager &receiver_manager)
	: device_def_(device_def), receiver_manager_(receiver_manager), dev_(), usb_dev_()
{
}

DeviceBase::~DeviceBase() {}

const std::unordered_map<std::wstring, std::vector<DeviceDefinition>> &DeviceDefinitionSet::GetAll() const
{
	return devices_;
}

void DeviceDefinitionSet::Load(const ConfigSet &) noexcept
{
	DeviceDefinition definition = {};
	definition.name = L"Mock";
	definition.device_interface_guid = kInterfaceGuid;
	devices_[L"MOCK"].push_back(definition);
}

DeviceType ParseDeviceType(const std::wstring &) noexcept
{
	return DeviceType::PX4;
}

const wchar_t *DeviceTypeName(DeviceType) noexcept
{
	return L"MOCK";
}

CreatedDevice CreateDevice(DeviceType, const std::wstring &path, const DeviceDefinition &definition,
			   std::uintptr_t index, ReceiverManager &receiver_manager)
{
	CreatedDevice created;
	created.device = std::make_shared<MockDevice>(path, definition, index, receiver_manager);
	created.has_card_reader = true;
	return created;
}

} // namespace px4

int main()
{
	px4::DeviceDefinitionSet definitions;
	definitions.Load(px4::ConfigSet());
	px4::ReceiverManager receiver_manager;
	{
		px4::DeviceManager manager(definitions, receiver_manager);
		TestListIsUsableDuringRemoval(manager);
		TestHeldReferenceBecomesUnavailable(manager);
		TestUnknownPathIsIgnored(manager);
	}
	Check(g_destroyed_while_available == 0, "no device is destroyed while available");

	if (g_failures) {
		std::fprintf(stderr, "device_manager_test: %d failure(s)\n", g_failures);
		return 1;
	}
	std::printf("device_manager_test: passed\n");
	return 0;
}
