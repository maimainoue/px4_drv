// SPDX-License-Identifier: GPL-2.0-only
extern "C" {
#include <ifdhandler.h>
#include <debuglog.h>
}

#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

/* PC/SC のマクロを避け、IPC 契約の名前付き定数を使う (ハンドラー本体と同じ)。 */
#undef MAX_ATR_SIZE

#include "card_command.hpp"

/*
 * ソケット方式 IFD ハンドラーの試験。カードパイプの向こう側は、リーダー一覧を
 * 差し替えられる模擬のカードサーバー (このファイル内) で受ける。
 * 確かめるのは、Linux の DeviceName (バス:アドレス) に対して別の機種のリーダーを
 * 選ばないことと、サーバーとの接続が切れた後の操作で再接続すること。
 */
namespace {

std::string last_log;

bool ReceiveExact(int fd, void *buffer, std::size_t length)
{
	auto *data = static_cast<std::uint8_t *>(buffer);
	while (length) {
		const ssize_t received = recv(fd, data, length, 0);
		if (received <= 0)
			return false;
		data += received;
		length -= static_cast<std::size_t>(received);
	}
	return true;
}

bool SendExact(int fd, const void *buffer, std::size_t length)
{
	const auto *data = static_cast<const std::uint8_t *>(buffer);
	while (length) {
		const ssize_t written = send(fd, data, length, MSG_NOSIGNAL);
		if (written <= 0)
			return false;
		data += written;
		length -= static_cast<std::size_t>(written);
	}
	return true;
}

class FakeCardServer {
public:
	explicit FakeCardServer(std::string socket_path) : path_(std::move(socket_path)) {}

	void SetReaders(std::vector<std::wstring> names)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		readers_ = std::move(names);
	}

	std::wstring LastReaderName()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		return last_reader_name_;
	}

	void Start()
	{
		std::filesystem::remove(path_);
		listen_fd_ = socket(AF_UNIX, SOCK_STREAM, 0);
		assert(listen_fd_ >= 0);
		sockaddr_un address{};
		address.sun_family = AF_UNIX;
		std::memcpy(address.sun_path, path_.c_str(), path_.size() + 1);
		assert(bind(listen_fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) == 0);
		assert(listen(listen_fd_, 4) == 0);
		stopping_ = false;
		thread_ = std::thread([this] { Serve(); });
	}

	void Stop()
	{
		stopping_ = true;
		if (listen_fd_ >= 0)
			shutdown(listen_fd_, SHUT_RDWR);
		{
			std::lock_guard<std::mutex> lock(mutex_);
			if (connection_fd_ >= 0)
				shutdown(connection_fd_, SHUT_RDWR);
		}
		if (thread_.joinable())
			thread_.join();
		if (listen_fd_ >= 0)
			close(listen_fd_);
		listen_fd_ = -1;
		std::filesystem::remove(path_);
	}

private:
	void Serve()
	{
		while (!stopping_) {
			const int connection = accept(listen_fd_, nullptr, nullptr);
			if (connection < 0)
				break;
			{
				std::lock_guard<std::mutex> lock(mutex_);
				connection_fd_ = connection;
			}
			px4::card_command::Command command{};
			while (ReceiveExact(connection, &command, sizeof(command))) {
				{
					std::lock_guard<std::mutex> lock(mutex_);
					last_reader_name_ = command.reader_name;
				}
				Respond(command);
				if (!SendExact(connection, &command, sizeof(command)))
					break;
			}
			close(connection);
			std::lock_guard<std::mutex> lock(mutex_);
			connection_fd_ = -1;
		}
	}

	void Respond(px4::card_command::Command &command)
	{
		using namespace px4::card_command;
		const Code code = command.code;
		command = Command{};
		command.code = code;
		command.status = Status::SUCCEEDED;
		command.error = Error::NONE;
		switch (code) {
		case Code::LIST_READERS: {
			std::lock_guard<std::mutex> lock(mutex_);
			command.reader_count = static_cast<std::uint32_t>(readers_.size());
			for (std::size_t i = 0; i < readers_.size(); ++i)
				std::wmemcpy(command.readers[i], readers_[i].c_str(),
					readers_[i].size() + 1);
			break;
		}
		case Code::STATUS:
		case Code::RESET:
			command.card_present = true;
			command.card_initialized = true;
			command.atr[0] = 0x3b;
			command.atr[1] = 0x80;
			command.atr[2] = 0x01;
			command.atr[3] = 0x81;
			command.atr_length = 4;
			break;
		case Code::TRANSMIT:
			command.data[0] = 0x90;
			command.data[1] = 0x00;
			command.data_length = 2;
			break;
		default:
			break;
		}
	}

	std::string path_;
	int listen_fd_ = -1;
	int connection_fd_ = -1;
	std::atomic<bool> stopping_{false};
	std::thread thread_;
	std::mutex mutex_;
	std::vector<std::wstring> readers_;
	std::wstring last_reader_name_;
};

/* DriverHost_PX4 と同じ FNV-1a で BUS:ADDRESS からリーダー ID を作る。 */
std::wstring ReaderIdForPath(const wchar_t *path)
{
	std::uint64_t hash = 14695981039346656037ULL;
	for (const wchar_t *p = path; *p; ++p) {
		hash ^= static_cast<std::uint16_t>(*p);
		hash *= 1099511628211ULL;
	}
	wchar_t id[17] = {};
	swprintf(id, 17, L"%016llX", static_cast<unsigned long long>(hash));
	return id;
}

} // namespace

/* pcscd のログ関数を模擬する (Log2 はこのマクロへ展開される)。 */
extern "C" void log_msg(const int, const char *format, ...)
{
	char message[1024];
	va_list args;
	va_start(args, format);
	std::vsnprintf(message, sizeof(message), format, args);
	va_end(args);
	last_log = message;
}

int main()
{
	char pattern[] = "/tmp/px4-sock-test-XXXXXX";
	char *directory = mkdtemp(pattern);
	assert(directory);
	const std::string runtime_dir(directory);
	assert(setenv("PX4_RUNTIME_DIR", runtime_dir.c_str(), 1) == 0);

	const std::wstring dt181 = L"PIXELA PIX-DT181-PU0 Smart Card Reader (ID: " +
		ReaderIdForPath(L"2:3") + L")";
	const std::wstring hz2w =
		L"I-O DATA GV-MVP/HZ2W Smart Card Reader (ID: 0123456789ABCDEF)";
	char device_name[] = "usb:06b8/102b:libudev:0:/dev/bus/usb/002/003";

	FakeCardServer server(runtime_dir + "/px4_card_pipe.sock");
	server.SetReaders({hz2w});
	server.Start();

	/* 別の機種のリーダーしか一覧に無い間は登録せず、対象のリーダーが現れたらそちらを選ぶ。 */
	std::atomic<bool> created{false};
	RESPONSECODE create_result = IFD_COMMUNICATION_ERROR;
	const auto started = std::chrono::steady_clock::now();
	std::thread creator([&] {
		create_result = IFDHCreateChannelByName(0, device_name);
		created = true;
	});
	std::this_thread::sleep_for(std::chrono::milliseconds(2500));
	assert(!created.load());
	server.SetReaders({hz2w, dt181});
	creator.join();
	const auto elapsed = std::chrono::steady_clock::now() - started;
	assert(create_result == IFD_SUCCESS);
	assert(elapsed >= std::chrono::seconds(2));
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);
	assert(server.LastReaderName() == dt181);

	unsigned char atr[64]{};
	DWORD atr_length = sizeof(atr);
	assert(IFDHPowerICC(0, IFD_POWER_UP, atr, &atr_length) == IFD_SUCCESS);
	assert(atr_length == 4 && atr[0] == 0x3b && atr[3] == 0x81);
	assert(IFDHSetProtocolParameters(0, SCARD_PROTOCOL_T1, 0, 0, 0, 0) == IFD_SUCCESS);
	SCARD_IO_HEADER pci{1, sizeof(SCARD_IO_HEADER)}, received{};
	unsigned char apdu[] = {0x00, 0x84, 0x00, 0x00, 0x00};
	unsigned char reply[64]{};
	DWORD reply_length = sizeof(reply);
	assert(IFDHTransmitToICC(0, pci, apdu, sizeof(apdu), reply, &reply_length,
		&received) == IFD_SUCCESS);
	assert(reply_length == 2 && reply[0] == 0x90 && reply[1] == 0x00);

	/* サーバーが落ちたら、その操作は失敗する。サーバーが戻れば、pcscd ではなく
	 * ハンドラー側の次の操作で再接続し、同じリーダーで通信を再開する。 */
	server.Stop();
	assert(IFDHICCPresence(0) == IFD_COMMUNICATION_ERROR);
	server.Start();
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);
	assert(server.LastReaderName() == dt181);
	atr_length = sizeof(atr);
	assert(IFDHPowerICC(0, IFD_POWER_UP, atr, &atr_length) == IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(0, SCARD_PROTOCOL_T1, 0, 0, 0, 0) == IFD_SUCCESS);
	reply_length = sizeof(reply);
	assert(IFDHTransmitToICC(0, pci, apdu, sizeof(apdu), reply, &reply_length,
		&received) == IFD_SUCCESS);
	assert(reply_length == 2 && reply[0] == 0x90);

	/* 状態確認より先に APDU が切断に当たり、次の状態確認までにサーバーが戻る順序。
	 * pcscd がカードの電源を入れ直すのは状態確認のエラーを受けた後だけなので、
	 * 再接続できていても一度はエラーを返す。 */
	server.Stop();
	server.Start();
	reply_length = sizeof(reply);
	assert(IFDHTransmitToICC(0, pci, apdu, sizeof(apdu), reply, &reply_length,
		&received) != IFD_SUCCESS);
	assert(IFDHICCPresence(0) == IFD_COMMUNICATION_ERROR);
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);
	atr_length = sizeof(atr);
	assert(IFDHPowerICC(0, IFD_POWER_UP, atr, &atr_length) == IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(0, SCARD_PROTOCOL_T1, 0, 0, 0, 0) == IFD_SUCCESS);
	reply_length = sizeof(reply);
	assert(IFDHTransmitToICC(0, pci, apdu, sizeof(apdu), reply, &reply_length,
		&received) == IFD_SUCCESS);

	/* 状態確認が最初に切断に当たった場合、エラーは 1 回で足りる。 */
	server.Stop();
	server.Start();
	assert(IFDHICCPresence(0) == IFD_COMMUNICATION_ERROR);
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);

	/* pcscd がカードの電源を切った後の切断では、次の接続で電源が入るためエラーを足さない。 */
	atr_length = sizeof(atr);
	assert(IFDHPowerICC(0, IFD_POWER_UP, atr, &atr_length) == IFD_SUCCESS);
	assert(IFDHPowerICC(0, IFD_POWER_DOWN, atr, &atr_length) == IFD_SUCCESS);
	server.Stop();
	server.Start();
	assert(IFDHICCPresence(0) == IFD_COMMUNICATION_ERROR);
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);

	/* pcscd は使われていないカードの電源を切り、開いたままのハンドルの SCardReconnect(LEAVE) では
	 * 電源を入れずにプロトコルの設定だけを行う。 */
	assert(IFDHPowerICC(0, IFD_POWER_UP, atr, &atr_length) == IFD_SUCCESS);
	assert(IFDHPowerICC(0, IFD_POWER_DOWN, atr, &atr_length) == IFD_SUCCESS);
	assert(IFDHSetProtocolParameters(0, SCARD_PROTOCOL_T1, 0, 0, 0, 0) == IFD_SUCCESS);
	reply_length = sizeof(reply);
	assert(IFDHTransmitToICC(0, pci, apdu, sizeof(apdu), reply, &reply_length,
		&received) == IFD_SUCCESS);

	/* 電源を切った後でも、接続が切れた場合はプロトコルの設定だけでは再開しない。 */
	assert(IFDHPowerICC(0, IFD_POWER_DOWN, atr, &atr_length) == IFD_SUCCESS);
	server.Stop();
	server.Start();
	assert(IFDHICCPresence(0) == IFD_COMMUNICATION_ERROR);
	assert(IFDHICCPresence(0) == IFD_ICC_PRESENT);
	assert(IFDHSetProtocolParameters(0, SCARD_PROTOCOL_T1, 0, 0, 0, 0) != IFD_SUCCESS);

	assert(IFDHCloseChannel(0) == IFD_SUCCESS);
	server.Stop();
	std::filesystem::remove_all(runtime_dir);
	std::puts("ifdhandler_socket_test: passed");
}
