// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only access to the Pocket 3 standard UVC Roll Absolute control.
 *
 * This helper does not register a USB driver, claim an interface, detach
 * uvcvideo, change configuration, reset USB, or send any SET request. The
 * existing camera driver remains bound. No arbitrary USB command is exposed.
 *
 * Each new file open/read obtains one snapshot, returned as one JSON line.
 * Values are raw signed UVC integers, not a calibrated camera pose. UVC's
 * nominal unit for Roll Absolute is degrees; device semantics need checking.
 */
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/usb.h>
#include <asm/unaligned.h>

#define POCKET3_VENDOR             0x2ca3
#define POCKET3_PRODUCT            0x0023
#define POCKET3_VC_INTERFACE       0
#define POCKET3_CAMERA_TERMINAL    1
#define UVC_ROLL_ABSOLUTE          0x0f
#define UVC_REQUEST_GET_CUR        0x81
#define UVC_REQUEST_GET_MIN        0x82
#define UVC_REQUEST_GET_MAX        0x83
#define UVC_REQUEST_GET_RES        0x84
#define UVC_REQUEST_GET_INFO       0x86
#define POCKET3_REQUEST_TIMEOUT_MS 1000

struct pocket3_snapshot {
	char text[384];
	size_t length;
	bool ready;
	struct mutex mutex;
};

struct pocket3_match {
	struct usb_device *device;
	unsigned int count;
};

/* Serialize this helper's readers. uvcvideo keeps its own control locks. */
static DEFINE_MUTEX(pocket3_query_mutex);

static int pocket3_find(struct usb_device *device, void *opaque)
{
	struct pocket3_match *match = opaque;

	if (le16_to_cpu(device->descriptor.idVendor) != POCKET3_VENDOR ||
	    le16_to_cpu(device->descriptor.idProduct) != POCKET3_PRODUCT)
		return 0;

	match->count++;
	if (match->count == 1) {
		match->device = usb_get_dev(device);
		return 0;
	}

	/* Never select an arbitrary camera when multiple Pocket 3s are attached. */
	return -ENOTUNIQ;
}

/* Called with the USB device locked so the active interface stays valid. */
static int pocket3_check_interface(struct usb_device *device)
{
	struct usb_interface *interface;
	struct usb_host_interface *alt;
	const unsigned char *extra;
	int remaining, length;

	if (device->state != USB_STATE_CONFIGURED)
		return -ENODEV;
	interface = usb_ifnum_to_if(device, POCKET3_VC_INTERFACE);
	if (!interface || !interface->cur_altsetting)
		return -ENODEV;
	alt = interface->cur_altsetting;
	if (alt->desc.bInterfaceClass != USB_CLASS_VIDEO ||
	    alt->desc.bInterfaceSubClass != 1)
		return -EOPNOTSUPP;
	/* Do not dereference interface->dev.driver: a concurrent driver unbind
	 * uses the interface's separate device lock. This helper never claims,
	 * unbinds or modifies that driver, so no driver pointer is needed here.
	 */

	/* Check the advertised Camera Terminal 1 and its Roll Absolute bit 13. */
	extra = alt->extra;
	remaining = alt->extralen;
	while (extra && remaining >= 3) {
		length = extra[0];
		if (length < 3 || length > remaining)
			return -EPROTO;
		if (extra[1] == 0x24 && extra[2] == 0x02 && length >= 15 &&
		    extra[3] == POCKET3_CAMERA_TERMINAL &&
		    extra[4] == 0x01 && extra[5] == 0x02) {
			if (extra[14] < 2 || length < 15 + extra[14] ||
			    !(extra[16] & 0x20))
				return -EOPNOTSUPP;
			return 0;
		}
		extra += length;
		remaining -= length;
	}
	return -EOPNOTSUPP;
}

/* Only the five fixed device-to-host GET requests below can reach this path. */
static int pocket3_get(struct usb_device *device, u8 request, u8 *buffer,
		       u16 length)
{
	int received;

	if (!((request == UVC_REQUEST_GET_INFO && length == 1) ||
	      ((request == UVC_REQUEST_GET_CUR || request == UVC_REQUEST_GET_MIN ||
		request == UVC_REQUEST_GET_MAX || request == UVC_REQUEST_GET_RES) &&
	       length == 2)))
		return -EINVAL;

	received = usb_control_msg(device, usb_rcvctrlpipe(device, 0), request,
		USB_DIR_IN | USB_TYPE_CLASS | USB_RECIP_INTERFACE,
		UVC_ROLL_ABSOLUTE << 8,
		(POCKET3_CAMERA_TERMINAL << 8) | POCKET3_VC_INTERFACE,
		buffer, length, POCKET3_REQUEST_TIMEOUT_MS);
	if (received < 0)
		return received;
	return received == length ? 0 : -EPROTO;
}

static int pocket3_read_snapshot(struct pocket3_snapshot *snapshot)
{
	struct pocket3_match match = { };
	struct usb_device *device = NULL;
	u8 *buffer;
	u8 info;
	s16 roll_current, minimum, maximum, resolution;
	int result;
	u64 host_time_ns;

	result = mutex_lock_interruptible(&pocket3_query_mutex);
	if (result)
		return result;

	result = usb_for_each_dev(&match, pocket3_find);
	device = match.device;
	if (result || match.count != 1 || !device) {
		if (!result)
			result = -ENODEV;
		goto out_reference;
	}
	/* usb_control_msg() requires a DMA-compatible, dynamically allocated buf. */
	buffer = kmalloc(2, GFP_KERNEL);
	if (!buffer) {
		result = -ENOMEM;
		goto out_reference;
	}

	usb_lock_device(device);
	result = pocket3_check_interface(device);
	if (result)
		goto out_unlock;
	result = pocket3_get(device, UVC_REQUEST_GET_INFO, buffer, 1);
	if (result)
		goto out_unlock;
	info = buffer[0];
	if (!(info & 0x01)) {
		result = -EOPNOTSUPP;
		goto out_unlock;
	}
	result = pocket3_get(device, UVC_REQUEST_GET_CUR, buffer, 2);
	if (result)
		goto out_unlock;
	roll_current = (s16)get_unaligned_le16(buffer);
	/* Timestamp the actual current-value response, not the later range reads. */
	host_time_ns = ktime_get_real_ns();
	result = pocket3_get(device, UVC_REQUEST_GET_MIN, buffer, 2);
	if (result)
		goto out_unlock;
	minimum = (s16)get_unaligned_le16(buffer);
	result = pocket3_get(device, UVC_REQUEST_GET_MAX, buffer, 2);
	if (result)
		goto out_unlock;
	maximum = (s16)get_unaligned_le16(buffer);
	result = pocket3_get(device, UVC_REQUEST_GET_RES, buffer, 2);
	if (result)
		goto out_unlock;
	resolution = (s16)get_unaligned_le16(buffer);
	snapshot->length = scnprintf(snapshot->text, sizeof(snapshot->text),
		"{\"version\":1,\"roll_raw\":%d,\"minimum\":%d,"
		"\"maximum\":%d,\"resolution\":%d,\"info\":%u,"
		"\"usb_bus\":%u,\"usb_address\":%u,\"host_time_ns\":%llu}\n",
		roll_current, minimum, maximum, resolution, info,
		device->bus->busnum, device->devnum,
		(unsigned long long)host_time_ns);
	snapshot->ready = true;
	result = 0;

out_unlock:
	usb_unlock_device(device);
	kfree(buffer);
out_reference:
	usb_put_dev(device);
	mutex_unlock(&pocket3_query_mutex);
	return result;
}

static int pocket3_open(struct inode *inode, struct file *file)
{
	struct pocket3_snapshot *snapshot;
	int result;

	snapshot = kzalloc(sizeof(*snapshot), GFP_KERNEL);
	if (!snapshot)
		return -ENOMEM;
	mutex_init(&snapshot->mutex);
	result = nonseekable_open(inode, file);
	if (result) {
		kfree(snapshot);
		return result;
	}
	file->private_data = snapshot;
	return 0;
}

static ssize_t pocket3_read(struct file *file, char __user *buffer,
			    size_t count, loff_t *position)
{
	struct pocket3_snapshot *snapshot = file->private_data;
	ssize_t result;

	if (!count)
		return 0;
	result = mutex_lock_interruptible(&snapshot->mutex);
	if (result)
		return result;
	if (!snapshot->ready) {
		result = pocket3_read_snapshot(snapshot);
		if (result)
			goto out;
	}
	result = simple_read_from_buffer(buffer, count, position,
					 snapshot->text, snapshot->length);
out:
	mutex_unlock(&snapshot->mutex);
	return result;
}

static int pocket3_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	file->private_data = NULL;
	return 0;
}

static const struct file_operations pocket3_operations = {
	.owner = THIS_MODULE,
	.open = pocket3_open,
	.read = pocket3_read,
	.release = pocket3_release,
	.llseek = no_llseek,
};

static struct miscdevice pocket3_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "pocket3_roll",
	.fops = &pocket3_operations,
	.mode = 0444,
};

static int __init pocket3_roll_init(void)
{
	return misc_register(&pocket3_device);
}

static void __exit pocket3_roll_exit(void)
{
	misc_deregister(&pocket3_device);
}

module_init(pocket3_roll_init);
module_exit(pocket3_roll_exit);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Sensor Hub contributors");
MODULE_DESCRIPTION("Read-only Pocket 3 UVC Roll Absolute telemetry helper");
MODULE_VERSION("0.1.0");
