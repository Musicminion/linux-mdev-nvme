
obj-$(CONFIG_NVME_MDEV_VFIO) 	+=	nvme-mdev.o

nvme-mdev-y += adm.o events.o instance.o host.o io.o irq.o \
	       udata.o viommu.o vns.o vsq.o vcq.o vctrl.o mmio.o pci.o sched.o

# for the tracepoints (trace.h)
ccflags-y += -I$(src)
