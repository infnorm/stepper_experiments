from matplotlib import pylab as plt
import math
fsys = 125000000

fs = []
actual_fs = []
relerror = []
divisors = []
delays = []
pulse_widths = []

fmin = 1
fmax = 1000000

def calc(f):

    if f < 125000//2:
        fdiv = 128
    else:
        fdiv = int(fsys / (16. * f)) # // 16
    delay = fsys / (fdiv * f) - 15
    if delay < 1: delay = 1
    delay = int(delay)
    duration_per_pio_cycle = 1./(fsys // fdiv)
    duration_per_step = duration_per_pio_cycle * (delay+15)
    pulse_width = duration_per_pio_cycle * 15./2
    true_f = 1./duration_per_step

    return true_f, fdiv, delay


def graph():
    for f in range(fmin,fmax,1):
        if f < 125000//2:
            fdiv = 128
        else:
            fdiv = int(fsys / (16. * f)) # // 16
        delay = fsys / (fdiv * f) - 15
        if delay < 1: delay = 1
        delay = int(delay)
        duration_per_pio_cycle = 1./(fsys // fdiv)
        duration_per_step = duration_per_pio_cycle * (delay+15)
        pulse_width = duration_per_pio_cycle * 15./2
        true_f = 1./duration_per_step
        fs.append(f)
        actual_fs.append(true_f)
        relerror.append(math.fabs(true_f - f)/ f)
        divisors.append(fdiv)
        delays.append(delay)
        pulse_widths.append(pulse_width)

    plt.subplot(3, 2, 1) # 1 row, 2 columns, first plot
    plt.plot(fs, actual_fs,'.')        
    plt.xlabel('frequency desired')
    plt.ylabel('frequency obtained')
    plt.subplot(3, 2, 2) # 1 row, 2 columns, first plot
    plt.plot(fs, relerror,'.')
    plt.ylabel('relerror')
    plt.subplot(3, 2, 3) # 1 row, 2 columns, first plot
    plt.plot(fs, divisors)
    plt.ylabel('divisor')
    plt.subplot(3, 2, 4) # 1 row, 2 columns, first plot
    plt.plot(fs, delays)
    plt.ylim([0,1000])
    plt.ylabel('delay')
    plt.subplot(3, 2, 5) # 1 row, 2 columns, first plot
    plt.plot(fs, pulse_widths, '-', [fmin,fmax], [2.5e-6, 2.5e-6])
    plt.ylabel('pulse_widths')
    plt.show()

print(calc(7812400))
#graph()