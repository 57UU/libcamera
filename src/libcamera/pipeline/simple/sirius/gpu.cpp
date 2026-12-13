/* SPDX-License-Identifier: GPL-2.0-only */
#include "gpu.h"

#include <algorithm>
#include <array>
#include <bit>
#include <fcntl.h>
#include <iostream>
#include <map>
#include <sys/stat.h>
#include <vulkan/vulkan.h>

#include "photo_raw.h"
#include "photo_rgba.h"

namespace sirius {

namespace {

void vkCheck(VkResult result, const char *action)
{
	if (result != VK_SUCCESS)
		throw std::runtime_error(std::string(action) + ": VkResult " + std::to_string(result));
}

constexpr auto dmaType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;

struct Buffer {
	VkBuffer buffer{};
	VkDeviceMemory memory{};
	VkDeviceSize size{};
};

struct Geometry {
	uint32_t width, height, strideWords, limit, rotate;
};

} /* namespace */

struct PhotoGpu::Impl {
	VkInstance instance{};
	VkPhysicalDevice physical{};
	VkDevice device{};
	VkQueue queue{};
	uint32_t family = 0;
	PFN_vkGetMemoryFdPropertiesKHR fdProperties{};
	VkDescriptorSetLayout layout{};
	VkPipelineLayout pipelineLayout{};
	VkDescriptorPool descriptors{};
	VkDescriptorSet set{};
	VkPipeline rawPipe{}, rgbaPipe{};
	VkCommandPool pool{};
	VkCommandBuffer cmd{};
	VkFence fence{};
	Geometry geometry{};
	FD tables;
	std::map<std::pair<dev_t, ino_t>, Buffer> imports;

	~Impl();
	void init();
	VkPipeline createPipeline(std::span<const uint32_t> code);
	VkBuffer bind(int fd, size_t bytes, uint32_t index);
	void run(VkPipeline pipeline, std::span<VkBuffer> buffers, uint32_t x, uint32_t y);
};

PhotoGpu::Impl::~Impl()
{
	if (device) {
		vkDeviceWaitIdle(device);
		vkDestroyFence(device, fence, nullptr);
		vkDestroyCommandPool(device, pool, nullptr);
		vkDestroyDescriptorPool(device, descriptors, nullptr);
		vkDestroyPipeline(device, rawPipe, nullptr);
		vkDestroyPipeline(device, rgbaPipe, nullptr);
		vkDestroyPipelineLayout(device, pipelineLayout, nullptr);
		vkDestroyDescriptorSetLayout(device, layout, nullptr);
		for (auto &[id, b] : imports) {
			vkDestroyBuffer(device, b.buffer, nullptr);
			vkFreeMemory(device, b.memory, nullptr);
		}
		vkDestroyDevice(device, nullptr);
	}
	if (instance)
		vkDestroyInstance(instance, nullptr);
}

void PhotoGpu::Impl::init()
{
	VkApplicationInfo app{};
	app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
	app.pApplicationName = "Sirius Photo";
	app.apiVersion = VK_API_VERSION_1_1;
	VkInstanceCreateInfo ci{};
	ci.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
	ci.pApplicationInfo = &app;
	vkCheck(vkCreateInstance(&ci, nullptr, &instance), "create instance");
	uint32_t n = 0;
	vkCheck(vkEnumeratePhysicalDevices(instance, &n, nullptr), "enumerate devices");
	std::vector<VkPhysicalDevice> devices(n);
	vkCheck(vkEnumeratePhysicalDevices(instance, &n, devices.data()), "read devices");
	for (auto gpu : devices) {
		VkPhysicalDeviceProperties props;
		vkGetPhysicalDeviceProperties(gpu, &props);
		if (props.vendorID != 0x5143 || props.deviceType != VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU)
			continue;
		vkGetPhysicalDeviceQueueFamilyProperties(gpu, &n, nullptr);
		std::vector<VkQueueFamilyProperties> queues(n);
		vkGetPhysicalDeviceQueueFamilyProperties(gpu, &n, queues.data());
		for (family = 0; family < n; ++family)
			if (queues[family].queueFlags & VK_QUEUE_COMPUTE_BIT)
				break;
		if (family < n) {
			physical = gpu;
			break;
		}
	}
	check(physical, "No Adreno compute queue");
	const char *exts[] = { VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
			       VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME,
			       VK_EXT_QUEUE_FAMILY_FOREIGN_EXTENSION_NAME };
	float priority = 0.5f;
	VkDeviceQueueCreateInfo qc{};
	qc.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	qc.queueFamilyIndex = family;
	qc.queueCount = 1;
	qc.pQueuePriorities = &priority;
	VkDeviceCreateInfo dc{};
	dc.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	dc.queueCreateInfoCount = 1;
	dc.pQueueCreateInfos = &qc;
	dc.enabledExtensionCount = std::size(exts);
	dc.ppEnabledExtensionNames = exts;
	vkCheck(vkCreateDevice(physical, &dc, nullptr, &device), "create device");
	vkGetDeviceQueue(device, family, 0, &queue);
	fdProperties = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
		vkGetDeviceProcAddr(device, "vkGetMemoryFdPropertiesKHR"));
	check(fdProperties, "No DMA-BUF properties");

	std::array<VkDescriptorSetLayoutBinding, 7> bindings{};
	for (unsigned int i = 0; i < bindings.size(); ++i)
		bindings[i] = { i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr };
	VkDescriptorSetLayoutCreateInfo lc{};
	lc.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	lc.bindingCount = bindings.size();
	lc.pBindings = bindings.data();
	vkCheck(vkCreateDescriptorSetLayout(device, &lc, nullptr, &layout), "descriptor layout");
	VkPushConstantRange range{ VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(geometry) };
	VkPipelineLayoutCreateInfo pc{};
	pc.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	pc.setLayoutCount = 1;
	pc.pSetLayouts = &layout;
	pc.pushConstantRangeCount = 1;
	pc.pPushConstantRanges = &range;
	vkCheck(vkCreatePipelineLayout(device, &pc, nullptr, &pipelineLayout), "pipeline layout");
	VkDescriptorPoolSize size{ VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, bindings.size() };
	VkDescriptorPoolCreateInfo dp{};
	dp.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	dp.maxSets = 1;
	dp.poolSizeCount = 1;
	dp.pPoolSizes = &size;
	vkCheck(vkCreateDescriptorPool(device, &dp, nullptr, &descriptors), "descriptor pool");
	VkDescriptorSetAllocateInfo da{};
	da.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	da.descriptorPool = descriptors;
	da.descriptorSetCount = 1;
	da.pSetLayouts = &layout;
	vkCheck(vkAllocateDescriptorSets(device, &da, &set), "allocate descriptors");
	rawPipe = createPipeline(photo_raw);
	rgbaPipe = createPipeline(photo_rgba);
	VkCommandPoolCreateInfo poolInfo{};
	poolInfo.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
	poolInfo.queueFamilyIndex = family;
	vkCheck(vkCreateCommandPool(device, &poolInfo, nullptr, &pool), "command pool");
	VkCommandBufferAllocateInfo ca{};
	ca.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
	ca.commandPool = pool;
	ca.commandBufferCount = 1;
	ca.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
	vkCheck(vkAllocateCommandBuffers(device, &ca, &cmd), "command buffer");
	VkFenceCreateInfo fc{};
	fc.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	vkCheck(vkCreateFence(device, &fc, nullptr, &fence), "fence");
}

VkPipeline PhotoGpu::Impl::createPipeline(std::span<const uint32_t> code)
{
	VkShaderModuleCreateInfo sc{};
	sc.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	sc.codeSize = code.size_bytes();
	sc.pCode = code.data();
	VkShaderModule shader;
	vkCheck(vkCreateShaderModule(device, &sc, nullptr, &shader), "shader");
	VkComputePipelineCreateInfo pc{};
	pc.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
	pc.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	pc.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
	pc.stage.module = shader;
	pc.stage.pName = "main";
	pc.layout = pipelineLayout;
	VkPipeline pipeline{};
	auto ret = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pc, nullptr, &pipeline);
	vkDestroyShaderModule(device, shader, nullptr);
	vkCheck(ret, "compute pipeline");
	return pipeline;
}

VkBuffer PhotoGpu::Impl::bind(int fd, size_t bytes, uint32_t index)
{
	struct stat st{};
	if (fstat(fd, &st))
		systemError("stat DMA-BUF");
	/* Camera and output pools are recycled. File descriptor numbers can
	 * change; the imported DMA-BUF inode lives until vkFreeMemory(). */
	auto [it, created] = imports.try_emplace(std::make_pair(st.st_dev, st.st_ino));
	Buffer &b = it->second;
	if (created) {
		check(imports.size() <= 48, "Photo import limit");
		b.size = bytes;
		VkExternalMemoryBufferCreateInfo ext{};
		ext.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
		ext.handleTypes = dmaType;
		VkBufferCreateInfo bc{};
		bc.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
		bc.pNext = &ext;
		bc.size = bytes;
		bc.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
		bc.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
		vkCheck(vkCreateBuffer(device, &bc, nullptr, &b.buffer), "buffer");
		VkMemoryRequirements req;
		vkGetBufferMemoryRequirements(device, b.buffer, &req);
		check(st.st_size > 0 && VkDeviceSize(st.st_size) >= req.size, "Short DMA-BUF");
		VkMemoryFdPropertiesKHR props{};
		props.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
		vkCheck(fdProperties(device, dmaType, fd, &props), "DMA-BUF properties");
		uint32_t bits = req.memoryTypeBits & props.memoryTypeBits;
		check(bits, "No matching GPU memory");
		FD copy(fcntl(fd, F_DUPFD_CLOEXEC, 0));
		if (!copy.isValid())
			systemError("dup DMA-BUF");
		VkImportMemoryFdInfoKHR import{};
		import.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
		import.handleType = dmaType;
		import.fd = copy.get();
		VkMemoryAllocateInfo ma{};
		ma.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
		ma.pNext = &import;
		ma.allocationSize = st.st_size;
		ma.memoryTypeIndex = std::countr_zero(bits);
		vkCheck(vkAllocateMemory(device, &ma, nullptr, &b.memory), "import DMA-BUF");
		(void)copy.release();
		vkCheck(vkBindBufferMemory(device, b.buffer, b.memory, 0), "bind DMA-BUF");
	}
	check(bytes == b.size, "DMA-BUF layout changed");
	VkDescriptorBufferInfo info{ b.buffer, 0, bytes };
	VkWriteDescriptorSet wr{};
	wr.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	wr.dstSet = set;
	wr.dstBinding = index;
	wr.descriptorCount = 1;
	wr.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	wr.pBufferInfo = &info;
	vkUpdateDescriptorSets(device, 1, &wr, 0, nullptr);
	return b.buffer;
}

void PhotoGpu::Impl::run(VkPipeline pipeline, std::span<VkBuffer> buffers, uint32_t x, uint32_t y)
{
	vkCheck(vkResetCommandPool(device, pool, 0), "reset command pool");
	VkCommandBufferBeginInfo begin{};
	begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	vkCheck(vkBeginCommandBuffer(cmd, &begin), "begin compute");
	/* CAMSS, the CPU and BPS are foreign owners. The last buffer in
	 * each pass is the only output. Retire all GPU accesses before
	 * returning a buffer to the next owner. */
	auto transfer = [&](bool acquire) {
		std::array<VkBufferMemoryBarrier, 5> barriers{};
		for (size_t i = 0; i < buffers.size(); ++i) {
			auto access = i + 1 == buffers.size() ? VK_ACCESS_SHADER_WRITE_BIT : VK_ACCESS_SHADER_READ_BIT;
			auto &bar = barriers[i];
			bar.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
			bar.srcQueueFamilyIndex = acquire ? VK_QUEUE_FAMILY_FOREIGN_EXT : family;
			bar.dstQueueFamilyIndex = acquire ? family : VK_QUEUE_FAMILY_FOREIGN_EXT;
			bar.srcAccessMask = acquire ? 0 : access;
			bar.dstAccessMask = acquire ? access : 0;
			bar.buffer = buffers[i];
			bar.size = VK_WHOLE_SIZE;
		}
		vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
				     VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr,
				     buffers.size(), barriers.data(), 0, nullptr);
	};
	transfer(true);
	vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
	vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelineLayout, 0, 1, &set, 0, nullptr);
	vkCmdPushConstants(cmd, pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(geometry), &geometry);
	vkCmdDispatch(cmd, x, y, 1);
	transfer(false);
	vkCheck(vkEndCommandBuffer(cmd), "end compute");
	VkSubmitInfo submit{};
	submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	submit.commandBufferCount = 1;
	submit.pCommandBuffers = &cmd;
	vkCheck(vkResetFences(device, 1, &fence), "reset fence");
	vkCheck(vkQueueSubmit(queue, 1, &submit, fence), "submit compute");
	vkCheck(vkWaitForFences(device, 1, &fence, VK_TRUE, 2000000000ULL), "wait for compute");
}

PhotoGpu::PhotoGpu() : gpu_(std::make_unique<Impl>())
{
	gpu_->init();
}

PhotoGpu::~PhotoGpu() = default;

void PhotoGpu::correct(Format f, std::span<const int> frames, int raw, int limit,
		       std::span<const uint16_t> linear, std::span<const uint16_t> mesh,
		       std::span<const uint16_t> gamma)
{
	auto &g = *gpu_;
	check(frames.size() == 3 && f.width % 16 == 0 && f.pitch % 4 == 0 &&
	      linear.size() == 4096 && mesh.size() == 884 && gamma.size() == 1024, "Photo table layout");
	g.geometry = { f.width, f.height, f.pitch / 4, uint32_t(limit), !f.grbg() };
	const unsigned int words = 5120 + f.width + f.height * 34;
	if (!g.tables.isValid())
		g.tables = heap(words * sizeof(uint32_t));
	{
		Mapping map(g.tables.get(), words * sizeof(uint32_t), Mapping::Write);
		auto *data = reinterpret_cast<uint32_t *>(map.data());
		std::copy(linear.begin(), linear.end(), data);
		std::copy(gamma.begin(), gamma.end(), data + 4096);
		data += 5120;
		for (unsigned int x = 0; x < f.width; ++x)
			*data++ = x * 16384 / (f.width - 1);
		for (unsigned int y = 0; y < f.height; ++y) {
			unsigned int fy = y * 12288 / (f.height - 1);
			unsigned int row = std::min(11u, fy >> 10);
			fy -= row << 10;
			for (unsigned int c = 0; c < 2; ++c) {
				auto *m = mesh.data() + ((y & 1) * 2 + c) * 221 + row * 17;
				for (unsigned int j = 0; j < 17; ++j)
					*data++ = (m[j] * (1024 - fy) + m[j + 17] * fy + 512) >> 10;
			}
		}
	}
	std::array buffers{ g.bind(g.tables.get(), words * 4, 6),
			    g.bind(frames[0], f.rawBytes(), 0), g.bind(frames[1], f.rawBytes(), 1),
			    g.bind(frames[2], f.rawBytes(), 2), g.bind(raw, f.rawBytes(), 3) };
	g.run(g.rawPipe, buffers, (f.width + 255) / 256, f.height);
}

void PhotoGpu::convert(int p010, int rgba)
{
	auto &g = *gpu_;
	unsigned int w = g.geometry.width, h = g.geometry.height;
	std::array buffers{ g.bind(g.tables.get(), (5120 + w + h * 34) * 4, 6),
			    g.bind(p010, w * h * 3, 4), g.bind(rgba, w * h * 4, 5) };
	g.run(g.rgbaPipe, buffers, (w + 31) / 32, (h + 15) / 16);
}

} /* namespace sirius */
