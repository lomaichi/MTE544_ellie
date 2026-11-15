import matplotlib.pyplot as plt
from utilities import FileReader




def _load(filename):
    headers, values = FileReader(filename).read_file()
    first_stamp = values[0][-1]
    time_list = [val[-1] - first_stamp for val in values]
    return headers, values, time_list


def _draw(axes, filename, headers, values, time_list, linestyle='-', prefix=''):
    axes[0].plot([lin[len(headers) - 3] for lin in values],
                 [lin[len(headers) - 2] for lin in values],
                 linestyle=linestyle, label=filename)

    for i in range(0, len(headers) - 1):
        axes[1].plot(time_list, [lin[i] for lin in values],
                     linestyle=linestyle, label=prefix + headers[i])


def plot_errors(filename, overlay=None):

    fig, axes = plt.subplots(2,1, figsize=(14,6))

    headers, values, time_list = _load(filename)
    prefix = filename + ": " if overlay else ''
    _draw(axes, filename, headers, values, time_list, '-', prefix)

    if overlay:
        o_headers, o_values, o_time_list = _load(overlay)
        _draw(axes, overlay, o_headers, o_values, o_time_list, '--', overlay + ": ")
        axes[0].legend()

    axes[0].set_title("state space")
    axes[0].grid()

    axes[1].set_title("each individual state")
    axes[1].legend()
    axes[1].grid()

    plt.show()


import argparse

if __name__=="__main__":

    parser = argparse.ArgumentParser(description='Process some files.')
    parser.add_argument('--files', nargs='+', required=True, help='List of files to process')
    parser.add_argument('--overlay', default=None, help='Optional file to overlay on top of each plot (dashed lines)')
    
    args = parser.parse_args()
    
    print("plotting the files", args.files)

    filenames=args.files
    for filename in filenames:
        plot_errors(filename, args.overlay)


