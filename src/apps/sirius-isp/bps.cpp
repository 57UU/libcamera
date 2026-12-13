/* SPDX-License-Identifier: GPL-2.0-only */
#include "bps.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <stdexcept>
#include <system_error>

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/sirius_bps.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

namespace sirius {

using Clock = std::chrono::steady_clock;
using namespace std::chrono;

namespace {

struct Packet {
	char tag[4];
	uint32_t width, height, pitch, count, us;
};
static_assert(sizeof(Packet) == 24);
constexpr size_t MaxFds = SIRIUS_BPS_MAX_FDS;

void send(int sock, Packet header, std::span<const int> fds)
{
	check(header.count == fds.size() && fds.size() <= MaxFds, "bad packet size");
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int) * MaxFds)]{};
	iovec iov{ &header, sizeof(header) };
	msghdr msg{};
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	msg.msg_control = control;
	msg.msg_controllen = CMSG_SPACE(fds.size_bytes());
	auto *c = CMSG_FIRSTHDR(&msg);
	c->cmsg_level = SOL_SOCKET;
	c->cmsg_type = SCM_RIGHTS;
	c->cmsg_len = CMSG_LEN(fds.size_bytes());
	memcpy(CMSG_DATA(c), fds.data(), fds.size_bytes());
	if (sendmsg(sock, &msg, MSG_NOSIGNAL) != sizeof(header))
		systemError("sendmsg");
}

Buffers receive(int sock, Packet &header)
{
	alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int) * MaxFds)]{};
	iovec iov{ &header, sizeof(header) };
	msghdr msg{};
	msg.msg_iov = &iov;
	msg.msg_iovlen = 1;
	msg.msg_control = control;
	msg.msg_controllen = sizeof(control);
	auto n = recvmsg(sock, &msg, MSG_CMSG_CLOEXEC);
	if (n < 0)
		systemError("recvmsg");
	Buffers result;
	if (!n)
		return result;
	for (auto *c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
		if (c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_RIGHTS)
			continue;
		auto *fds = reinterpret_cast<const int *>(CMSG_DATA(c));
		for (size_t i = 0; i < (c->cmsg_len - CMSG_LEN(0)) / sizeof(int); ++i)
			result.emplace_back(fds[i]);
	}
	check(n == sizeof(header) && !(msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) &&
	      !result.empty() && result.size() <= MaxFds && header.count == result.size(),
	      "bad DMA packet");
	return result;
}

std::vector<int> numbers(const Buffers &fds)
{
	std::vector<int> out;
	for (const auto &fd : fds)
		out.push_back(fd.get());
	return out;
}

void serve(int sock)
{
	Packet p{};
	Buffers inputs = receive(sock, p);
	if (inputs.empty())
		return;
	Format f{ p.width, p.height, p.pitch };
	check(f.valid(inputs.size()) && !memcmp(p.tag, f.grbg() ? "pgAA" : "pBAA", 4),
	      "invalid RAW10 packet");
	Buffers outputs;
	for (size_t i = 0; i < inputs.size(); ++i)
		outputs.emplace_back(heap(f.outputBytes()));
	p.us = submit(f, numbers(inputs), numbers(outputs));
	memcpy(p.tag, "P010", 4);
	p.pitch = f.width * 2;
	send(sock, p, numbers(outputs));
}

} /* namespace */

Worker::Worker()
{
	int pair[2];
	if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair))
		systemError("socketpair");
	socket_ = FD(pair[0]);
	FD child(pair[1]);
	timeval timeout{ 15, 0 };
	for (int fd : pair)
		if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)))
			systemError("socket timeout");
	pid_ = fork();
	if (pid_ < 0)
		systemError("fork");
	if (!pid_) {
		socket_.reset();
		try {
			serve(child.get());
			_exit(0);
		} catch (const std::exception &e) {
			std::cerr << "BPS worker: " << e.what() << '\n';
			_exit(1);
		}
	}
}

Worker::~Worker()
{
	socket_.reset();
	if (pid_ > 0)
		while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
}

Buffers Worker::exchange(Format f, std::span<const int> raw)
{
	check(f.valid(raw.size()), "unsupported DMA geometry");
	Packet p{ {}, f.width, f.height, f.pitch, uint32_t(raw.size()), 0 };
	memcpy(p.tag, f.grbg() ? "pgAA" : "pBAA", 4);
	send(socket_.get(), p, raw);
	Packet r{};
	auto result = receive(socket_.get(), r);
	check(!memcmp(r.tag, "P010", 4) && r.width == f.width && r.height == f.height &&
	      r.pitch == f.width * 2 && r.count == raw.size(), "invalid P010 reply");
	std::cerr << "SCM_RIGHTS " << f.width << 'x' << f.height << " stride=" << f.pitch
		  << " input_fds=" << raw.size() << " output_fds=" << result.size()
		  << " header_bytes=" << 2 * sizeof(Packet) << " ioctl_us=" << r.us << '\n';
	return result;
}

template<class F>
static void rejected(int expected, F call)
{
	try {
		call();
	} catch (const std::system_error &e) {
		if (e.code().value() == expected)
			return;
		throw;
	}
	throw std::runtime_error("invalid BPS request accepted");
}

void dmaTest()
{
	Worker worker;
	constexpr Format f{ 640, 480, 832 };
	Buffers buffers;
	for (int i = 0; i < 4; ++i) {
		buffers.emplace_back(heap(f.rawBytes()));
		Mapping m(buffers.back().get(), f.rawBytes(), Mapping::Write);
		for (unsigned int y = 0; y < f.height; ++y) {
			auto row = m.data() + y * f.pitch;
			for (unsigned int x = 0; x < 800; x += 5) {
				memset(row + x, 32 + 48 * i, 4);
				row[x + 4] = 85 * i;
			}
		}
	}
	auto raw = numbers(buffers);
	FD out = heap(f.outputBytes());
	FD small = heap(4096);
	FD alias(dup(raw[0]));
	std::array<int, 1> o{ out.get() }, a{ raw[0] }, s{ small.get() };
	rejected(EMSGSIZE, [&] { submit(f, s, o); });
	rejected(EMSGSIZE, [&] { submit(f, a, s); });
	rejected(EINVAL, [&] { submit(f, a, std::array{ alias.get() }); });
	rejected(EINVAL, [&] { submit(f, std::span(raw).first(2), std::array{ out.get(), out.get() }); });
	rejected(EBADF, [&] { submit(f, std::array{ -1 }, o); });
	rejected(EINVAL, [&] { submit({ 640, 480, 831 }, a, o); });
	auto results = worker.exchange(f, raw);
	for (size_t i = 0; i < results.size(); ++i) {
		Mapping dst(results[i].get(), f.outputBytes(), Mapping::Read);
		for (unsigned int j = 0; j < f.outputBytes() / 2; ++j)
			check(dst.words()[j] == (j < f.pixels() ? ((32 + 48 * i) * 4 + i) * 64 : 32768),
			      "DMA frame order or pixel mismatch");
	}
	std::cout << "Passed all 10-bit Y/UV words, frame order and 6 invalid DMA-BUF requests\n";
}

void batchTest()
{
	constexpr Format f{ 640, 480, 832 };
	std::vector<uint8_t> raw(f.rawBytes() * 8);
	std::vector<uint16_t> out(f.outputBytes() * 4);
	for (int i = 0; i < 8; ++i) {
		for (unsigned int y = 0; y < f.height; ++y) {
			auto row = raw.data() + i * f.rawBytes() + y * f.pitch;
			for (unsigned int x = 0; x < 800; x += 5) {
				memset(row + x, 16 + 28 * i, 4);
				row[x + 4] = 85 * (i % 4);
			}
		}
	}
	for (auto wrong : { sirius_bps_batch{ 0, 480, 1, 0, 0, 0 }, { 640, 0, 1, 0, 0, 0 },
			    { 640, 480, 9, 0, 0, 0 }, { 4032, 3024, 2, 0, 0, 0 },
			    { 640, 480, 1, 1, 0, 0 } })
		rejected(EINVAL, [&] { job(SIRIUS_BPS_PROCESS, &wrong); });
	sirius_bps_batch req{ f.width, f.height, 8, 0, uintptr_t(raw.data()), uintptr_t(out.data()) };
	job(SIRIUS_BPS_PROCESS, &req);
	for (int i = 0; i < 8; ++i) {
		auto values = out.data() + i * f.outputBytes() / 2;
		for (unsigned int j = 0; j < f.outputBytes() / 2; ++j)
			check(values[j] == (j < f.pixels() ? ((16 + 28 * i) * 4 + i % 4) * 64 : 32768),
			      "pointer batch mismatch");
	}
	std::cout << "Passed 8 frames and 5 invalid pointer requests\n";
}

void colorTest()
{
	constexpr Format f{ 640, 480, 800 };
	FD src = heap(f.rawBytes()), dst = heap(f.outputBytes());
	{
		Mapping m(src.get(), f.rawBytes(), Mapping::Write);
		for (unsigned int y = 0; y < f.height; ++y) {
			for (unsigned int x = 0; x < f.pitch; x += 5) {
				auto group = m.data() + y * f.pitch + x;
				group[0] = group[2] = 16;
				group[1] = group[3] = (y & 1) ? 208 : 16;
				group[4] = 0;
			}
		}
	}
	std::array in{ src.get() }, out{ dst.get() };
	Values zero(9), swap{ 0, 0, 1, 0, 1, 0, 1, 0, 0 };
	rejected(EINVAL, [&] { submit(f, in, out, &zero); });
	for (bool swapped : { true, false }) {
		submit(f, in, out, swapped ? &swap : nullptr);
		Mapping m(dst.get(), f.outputBytes(), Mapping::Read);
		auto *v = m.words() + 4096;
		auto expected = swapped ? std::array{ 152, 896, 450 } : std::array{ 294, 382, 896 };
		check(std::abs((v[0] >> 6) - expected[0]) <= 1 &&
		      std::abs((v[f.pixels()] >> 6) - expected[1]) <= 1 &&
		      std::abs((v[f.pixels() + 1] >> 6) - expected[2]) <= 1, "CCM mismatch");
	}
	std::cout << "Hardware CCM and default colour path OK\n";
}

/* Exercise the same fixed DMA pair and changing matrix as Photo, with
 * synthetic BGGR frames. The competing open must not steal the session.
 */
void streamTest()
{
	constexpr Format f{ 2016, 1512, 2528 };
	FD src = heap(f.rawBytes()), dst = heap(f.outputBytes());
	BpsStream stream;
	const Values identity{ 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	const Values swap{ 0, 0, 1, 0, 1, 0, 1, 0, 0 };
	for (int i = 0; i < 4; ++i) {
		int red = 60 + 40 * i;
		{
			Mapping m(src.get(), f.rawBytes(), Mapping::Write);
			for (unsigned int y = 0; y < f.height; ++y) {
				auto *line = m.data() + y * f.pitch;
				for (unsigned int x = 0; x < f.width; x += 4) {
					line[0] = line[2] = 16;
					line[1] = line[3] = y & 1 ? red : 16;
					line[4] = 0;
					line += 5;
				}
			}
		}
		stream.process(f, src.get(), dst.get(), i & 1 ? swap : identity);
		int y = 64 + ((red - 16) * 4 * (i & 1 ? 117 : 306) + 512) / 1024;
		Mapping out(dst.get(), f.outputBytes(), Mapping::Read);
		check(std::abs((out.words()[f.pixels() / 2 + 64] >> 6) - y) <= 1,
		      "Stale streaming BPS frame or colour matrix");
		if (i == 0) {
			BpsStream second;
			rejected(EBUSY, [&] { second.process(f, src.get(), dst.get(), identity); });
		}
	}
	stream.close();
	BpsStream next;
	next.process(f, src.get(), dst.get(), identity);
	std::cout << "Streaming BPS frame updates, ownership and reopen OK\n";
}

void compareTest()
{
	constexpr Format f{ 4032, 3024, 5056 };
	FD src = heap(f.rawBytes()), dst = heap(f.outputBytes());
	std::vector<uint8_t> out(f.outputBytes());
	std::array<int64_t, 5> direct, copied;
	for (int n = 0; n < 5; ++n) {
		{
			Mapping m(src.get(), f.rawBytes(), Mapping::Write);
			for (unsigned int y = 0; y < f.height; ++y)
				for (unsigned int x = 0; x < f.width * 5 / 4; ++x)
					m.data()[y * f.pitch + x] = x * 13 + x / 5 + ((y + n * 7) % 64) * 37;
		}
		for (int k = 0; k < 2; ++k) {
			if ((n + k) % 2) {
				direct[n] = submit(f, std::array{ src.get() }, std::array{ dst.get() });
			} else {
				Mapping raw(src.get(), f.rawBytes(), Mapping::Read);
				sirius_bps_batch req{ f.width, f.height, 1, 0,
						      uintptr_t(raw.data()), uintptr_t(out.data()) };
				copied[n] = job(SIRIUS_BPS_PROCESS, &req);
			}
		}
		Mapping result(dst.get(), f.outputBytes(), Mapping::Read);
		check(!memcmp(result.data(), out.data(), out.size()), "DMA and pointer paths differ");
	}
	std::sort(direct.begin(), direct.end());
	std::sort(copied.begin(), copied.end());
	std::cout << "4032x3024 ioctl medians copy_us=" << copied[2] << " dma_us=" << direct[2] << '\n';
}

void compare(Format f, int raw, int output)
{
	Mapping src(raw, f.rawBytes(), Mapping::Read);
	Mapping dst(output, f.outputBytes(), Mapping::Read);
	auto data = dst.words();
	for (unsigned int i = 0; i < f.outputBytes() / 2; ++i)
		check(!(data[i] & 63), "invalid P010 padding");
	uint64_t error = 0, count = 0;
	for (unsigned int y = 4; y + 4 < f.height; y += 16) {
		for (unsigned int x = 4; x + 4 < f.width; x += 16) {
			auto p = src.data() + y * f.pitch + x / 4 * 5;
			auto q = p + f.pitch;
			if (f.grbg())
				std::swap(p, q);
			int b = p[0] * 4 + (p[4] & 3), r = q[1] * 4 + ((q[4] >> 2) & 3);
			int g = p[1] * 4 + ((p[4] >> 2) & 3) + q[0] * 4 + (q[4] & 3);
			int expected = (601 * g + 234 * b + 612 * r + 1024) / 2048;
			auto l = data + y * f.width + x;
			int actual = (l[0] + l[1] + l[f.width] + l[f.width + 1]) / 256;
			error += std::abs(actual - expected);
			count++;
		}
	}
	std::cout << "sampled_cells=" << count << " mean_abs_Y_error=" << double(error) / count << "/1023\n";
	check(error <= count * 48, "RAW10 and P010 luma differ");
}

} /* namespace sirius */
